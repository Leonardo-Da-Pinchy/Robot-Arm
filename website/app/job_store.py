"""Job queue in SQLite: create, lease, ack, robot events, cancel.

Every function takes an open connection. Functions that write expect to run
inside ``db.transaction()`` so a request's changes are applied together.
"""

import json
import secrets

from . import jobs
from .clock import iso

STATE_LABELS = {
    "queued": "Waiting in the queue",
    "delivered": "Sent to the robot",
    "received": "Received by the robot",
    "rejected": "Rejected by the robot",
    "converted": "Converted for the arm",
    "awaiting_operator": "Waiting for the operator",
    "skipped": "Skipped by the operator",
    "planning": "Planning the arm's motion",
    "plan_failed": "Planning failed",
    "executing": "Drawing",
    "stopped": "Stopped",
    "completed": "Completed",
    "failed": "Failed",
    "cancelled": "Cancelled",
}


class EventConflict(Exception):
    """A robot event batch can't be applied (HTTP 409). ``job_state`` is the
    stored state, since nothing from the batch is kept."""

    def __init__(self, message, *, job_state, seq=None, error="transition_not_allowed"):
        super().__init__(message)
        self.message = message
        self.job_state = job_state
        self.seq = seq
        self.error = error


# --------------------------------------------------------------------------
# Reading
# --------------------------------------------------------------------------


def get_job(conn, job_id):
    return conn.execute("SELECT * FROM jobs WHERE job_id = ?", (job_id,)).fetchone()


def job_events(conn, job_id):
    return conn.execute("SELECT * FROM job_events WHERE job_id = ? ORDER BY id", (job_id,)).fetchall()


def count_waiting(conn):
    marks = ",".join("?" * len(jobs.WAITING_STATES))
    return conn.execute(f"SELECT COUNT(*) FROM jobs WHERE state IN ({marks})", jobs.WAITING_STATES).fetchone()[0]


def queue_position(conn, row):
    """1-based place among queued jobs, or None if the job isn't queued."""
    if row["state"] != "queued":
        return None
    ahead = conn.execute(
        "SELECT COUNT(*) FROM jobs WHERE state = 'queued' AND (created_at < ? OR (created_at = ? AND job_id < ?))",
        (row["created_at"], row["created_at"], row["job_id"]),
    ).fetchone()[0]
    return ahead + 1


def cancel_relay_ids(conn, now, relay_hours):
    """Cancelled jobs the robot may still hold, for the heartbeat reply."""
    rows = conn.execute(
        "SELECT job_id FROM jobs WHERE state = 'cancelled' AND cancel_relay = 1 AND cancelled_at >= ? "
        "ORDER BY cancelled_at, job_id",
        (now - relay_hours * 3600.0,),
    ).fetchall()
    return [row["job_id"] for row in rows]


# --------------------------------------------------------------------------
# Writing
# --------------------------------------------------------------------------


def add_event(conn, job_id, *, source, state, now, detail=None, seq=None, at=None, part=None, parts=None,
              progress=None):
    conn.execute(
        "INSERT INTO job_events (job_id, source, seq, at, received_at, state, detail, part, parts, progress) "
        "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
        (job_id, source, seq, at or iso(now, millis=True), now, state, detail, part, parts, progress),
    )


def create_job(conn, job, cancel_key_hash, now):
    """Store a validated job as ``queued``."""
    conn.execute(
        "INSERT INTO jobs (job_id, job_json, format_version, catalog_version, patch_id, title, state, "
        "cancel_key_hash, created_at, updated_at) VALUES (?, ?, ?, ?, ?, ?, 'queued', ?, ?, ?)",
        (
            job["job_id"],
            jobs.canonical_json(job),
            job["version"],
            job["target"]["catalog_version"],
            job["target"]["patch_id"],
            job["title"],
            cancel_key_hash,
            now,
            now,
        ),
    )
    add_event(conn, job["job_id"], source="server", state="queued", now=now, detail="Submitted.")


def _set_state(conn, job_id, state, now, **columns):
    assignments = ", ".join(f"{name} = ?" for name in columns)
    sql = "UPDATE jobs SET state = ?, updated_at = ?" + (f", {assignments}" if assignments else "")
    conn.execute(sql + " WHERE job_id = ?", (state, now, *columns.values(), job_id))


def has_expired_leases(conn, now):
    return conn.execute(
        "SELECT EXISTS (SELECT 1 FROM leases WHERE status = 'active' AND expires_at <= ?)", (now,)
    ).fetchone()[0] == 1


def expire_leases(conn, now):
    """Return delivered jobs whose lease has run out to the queue."""
    rows = conn.execute(
        "SELECT l.lease_id, l.job_id, j.state FROM leases l JOIN jobs j ON j.job_id = l.job_id "
        "WHERE l.status = 'active' AND l.expires_at <= ?",
        (now,),
    ).fetchall()
    for row in rows:
        conn.execute("UPDATE leases SET status = 'expired' WHERE lease_id = ?", (row["lease_id"],))
        if row["state"] == "delivered":
            _set_state(conn, row["job_id"], "queued", now)
            add_event(conn, row["job_id"], source="server", state="queued", now=now,
                      detail="The robot didn't confirm in time, so the job is back in the queue.")
    return len(rows)


def lease_next_job(conn, now, lease_seconds, accepted_versions, catalog_version):
    """Lease the oldest queued job the robot can take, or return None.

    Only jobs whose format version the robot accepts and whose catalog
    version is the robot's current one are offered.
    """
    expire_leases(conn, now)
    versions = sorted({int(v) for v in accepted_versions})
    if not versions or not catalog_version:
        return None
    marks = ",".join("?" * len(versions))
    row = conn.execute(
        f"SELECT job_id, job_json, delivery_count FROM jobs WHERE state = 'queued' AND format_version IN ({marks}) "
        "AND catalog_version = ? ORDER BY created_at, job_id LIMIT 1",
        (*versions, catalog_version),
    ).fetchone()
    if row is None:
        return None
    lease_id = "ls_" + secrets.token_urlsafe(18)
    expires_at = now + lease_seconds
    conn.execute(
        "INSERT INTO leases (lease_id, job_id, issued_at, expires_at, status) VALUES (?, ?, ?, ?, 'active')",
        (lease_id, row["job_id"], now, expires_at),
    )
    attempt = row["delivery_count"] + 1
    _set_state(conn, row["job_id"], "delivered", now, delivery_count=attempt)
    detail = "Sent to the robot." if attempt == 1 else f"Sent to the robot again (attempt {attempt})."
    add_event(conn, row["job_id"], source="server", state="delivered", now=now, detail=detail)
    return {"lease_id": lease_id, "lease_expires_at": iso(expires_at, millis=True), "job": json.loads(row["job_json"])}


# Ack outcomes.
ACK_OK = "ok"
ACK_JOB_NOT_FOUND = "job_not_found"
ACK_LEASE_UNKNOWN = "lease_unknown"
ACK_LEASE_EXPIRED = "lease_expired"
ACK_CONFLICT = "conflict"


def ack_job(conn, job_id, lease_id, result, reason, now):
    """Apply the robot's ack. Returns ``(outcome, message)``.

    A repeated ack of the same lease with the same result is accepted again
    (the robot may not have seen the first reply).
    """
    job = get_job(conn, job_id)
    if job is None:
        return ACK_JOB_NOT_FOUND, "No such job."
    lease = conn.execute("SELECT * FROM leases WHERE lease_id = ?", (lease_id,)).fetchone()
    if lease is None or lease["job_id"] != job_id:
        return ACK_LEASE_UNKNOWN, "Unknown lease for this job."
    if lease["status"] == "acked":
        if lease["result"] == result:
            return ACK_OK, "Already acknowledged."
        return ACK_CONFLICT, f"This lease was already acknowledged as {lease['result']}."
    if lease["status"] == "active" and lease["expires_at"] <= now:
        expire_leases(conn, now)
        return ACK_LEASE_EXPIRED, "The lease has expired; the job is back in the queue."
    if lease["status"] != "active":
        return ACK_LEASE_EXPIRED, "The lease is no longer active."
    if job["state"] != "delivered":
        return ACK_CONFLICT, f"The job is {job['state']}, not delivered."

    conn.execute("UPDATE leases SET status = 'acked', result = ?, acked_at = ? WHERE lease_id = ?",
                 (result, now, lease_id))
    _set_state(conn, job_id, result, now)
    default = "The robot has the job." if result == "received" else "The robot couldn't accept the job."
    add_event(conn, job_id, source="robot", state=result, now=now, detail=reason or default)
    return ACK_OK, ""


def apply_robot_events(conn, job_id, events, now):
    """Apply a batch of robot events, all or nothing.

    Events whose ``seq`` is already stored are skipped. Returns the number of
    new events stored. Raises ``EventConflict`` if any new event isn't allowed;
    then nothing from the batch is stored.
    """
    job = get_job(conn, job_id)
    stored = {
        row["seq"]
        for row in conn.execute("SELECT seq FROM job_events WHERE job_id = ? AND seq IS NOT NULL", (job_id,))
    }
    state = job["state"]
    relay_open = bool(job["cancel_relay"])
    last_seq = job["last_seq"]
    started = job["started_at"] is not None
    part, parts, progress = job["part"], job["parts"], job["progress"]
    applied = 0

    for event in sorted(events, key=lambda e: e["seq"]):
        seq = event["seq"]
        if seq in stored:
            continue
        if seq < last_seq:
            raise EventConflict(
                f"Event seq {seq} arrived after seq {last_seq}; events must be sent in order. "
                "Nothing from this batch was stored.",
                job_state=job["state"], seq=seq, error="out_of_order",
            )
        new = event["state"]
        effect = jobs.robot_event_effect(state, new, relay_open)
        if effect == jobs.REFUSE:
            raise EventConflict(
                f"Event seq {seq}: a job that is {state} can't become {new}. Nothing from this batch was stored.",
                job_state=job["state"], seq=seq,
            )

        if effect == jobs.LATE_CANCEL:
            add_event(conn, job_id, source="server", state=new, now=now,
                      detail="The cancel reached the robot after the operator had started this drawing, "
                             "so it goes on.")
        if effect in (jobs.APPLY, jobs.LATE_CANCEL):
            if state == "delivered" and new != "delivered":
                conn.execute("UPDATE leases SET status = 'closed' WHERE job_id = ? AND status = 'active'", (job_id,))
            state = new
        if effect in (jobs.NOTE, jobs.LATE_CANCEL):
            relay_open = False
        if new in jobs.WORK_STARTED_STATES and effect != jobs.NOTE:
            started = True

        if event.get("part") is not None:
            part = event["part"]
        if event.get("parts") is not None:
            parts = event["parts"]
        if event.get("progress") is not None:
            progress = event["progress"]
        add_event(conn, job_id, source="robot", state=new, now=now, seq=seq, at=event["at"],
                  detail=event.get("detail") or None, part=event.get("part"), parts=event.get("parts"),
                  progress=event.get("progress"))
        stored.add(seq)
        last_seq = max(last_seq, seq)
        applied += 1

    if applied:
        conn.execute(
            "UPDATE jobs SET state = ?, updated_at = ?, last_seq = ?, cancel_relay = ?, part = ?, parts = ?, "
            "progress = ?, started_at = COALESCE(started_at, ?) WHERE job_id = ?",
            (state, now, last_seq, int(relay_open), part, parts, progress, now if started else None, job_id),
        )
    return applied


def cancel_job(conn, job_id, now, detail):
    """Cancel a job if its state allows it. Returns ``(ok, message)``."""
    expire_leases(conn, now)
    job = get_job(conn, job_id)
    started = job["started_at"] is not None
    if not jobs.cancel_allowed(job["state"], started):
        return False, cancel_refusal(job["state"], started)
    _set_state(conn, job_id, "cancelled", now, cancelled_at=now, cancel_relay=int(job["delivery_count"] > 0))
    add_event(conn, job_id, source="server", state="cancelled", now=now, detail=detail)
    return True, ""


def cancel_refusal(state, started):
    if state in jobs.TERMINAL_STATES:
        return f"This job is already {STATE_LABELS[state].lower()}."
    if state in ("delivered", "received", "converted"):
        return "The robot is picking up this job right now. Try again in a few seconds."
    if started or state in jobs.WORK_STARTED_STATES:
        return "The operator has started this drawing, so it can't be cancelled from here."
    return "This job can't be cancelled now."


def cancel_stale_catalog_jobs(conn, catalog_version, now):
    """Cancel queued jobs drawn for another catalog version; they can't be delivered."""
    rows = conn.execute(
        "SELECT job_id, delivery_count FROM jobs WHERE state = 'queued' AND catalog_version != ?",
        (catalog_version,),
    ).fetchall()
    for row in rows:
        _set_state(conn, row["job_id"], "cancelled", now, cancelled_at=now,
                   cancel_relay=int(row["delivery_count"] > 0))
        add_event(conn, row["job_id"], source="server", state="cancelled", now=now,
                  detail="The robot's surfaces changed before this drawing was sent, so it can't be drawn. "
                         "Please draw it again.")
    return len(rows)
