"""Request limits that take the place of logins (PLAN.md section 2).

- Per-IP submit limit: at most ``SUBMIT_LIMIT_PER_HOUR`` jobs per address in
  any hour. The address is kept only in ``submit_log`` rows, which are deleted
  once they are an hour old.
- Queue cap: new submissions are refused while ``QUEUE_CAP`` jobs are waiting
  (queued, or with the robot but not yet planned).
- Body size: ``MAX_CONTENT_LENGTH`` (1 MB), enforced by Flask.
"""

import math

from flask import current_app

from . import job_store

WINDOW_S = 3600.0


class LimitError(Exception):
    def __init__(self, status, error, message, retry_after=None):
        super().__init__(message)
        self.status = status
        self.error = error
        self.message = message
        self.retry_after = retry_after


def purge_submit_log(conn, now):
    conn.execute("DELETE FROM submit_log WHERE at <= ?", (now - WINDOW_S,))


def check_submit_allowed(conn, ip, now):
    """Raise ``LimitError`` if this address or the queue is over its limit."""
    config = current_app.config
    purge_submit_log(conn, now)
    limit = config["SUBMIT_LIMIT_PER_HOUR"]
    rows = conn.execute("SELECT at FROM submit_log WHERE ip = ? ORDER BY at", (ip,)).fetchall()
    if len(rows) >= limit:
        retry_after = max(1, math.ceil(rows[0]["at"] + WINDOW_S - now))
        minutes = max(1, math.ceil(retry_after / 60))
        raise LimitError(
            429, "rate_limited",
            f"You've sent {limit} drawings in the last hour, which is the limit. "
            f"Please try again in about {minutes} minute{'s' if minutes != 1 else ''}.",
            retry_after,
        )
    cap = config["QUEUE_CAP"]
    if job_store.count_waiting(conn) >= cap:
        raise LimitError(
            503, "queue_full",
            f"The queue is full ({cap} drawings are waiting for the robot). Please try again later.",
            300,
        )


def record_submit(conn, ip, now):
    conn.execute("INSERT INTO submit_log (ip, at) VALUES (?, ?)", (ip, now))
