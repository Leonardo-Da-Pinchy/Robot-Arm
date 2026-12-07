#!/usr/bin/env python3
"""Fake robot: stands in for the Jetson web bridge during development.

Standard library only. It uploads a surface catalog, sends heartbeats, polls
for a job, checks it, acks it, and replays a full event sequence through to
``completed`` (or another outcome), following PLAN.md section 3.

    python tools/fake_robot.py --url http://127.0.0.1:5000 --token-file /path/to/token

The token can also come from ``--token`` or ``PINCHY_ROBOT_TOKEN``. Run
``python tools/fake_robot.py --help`` for the options.
"""

import argparse
import hashlib
import json
import os
import sys
import time
import urllib.error
import urllib.request
from datetime import datetime, timezone
from pathlib import Path

BRIDGE_VERSION = "fake-robot-1"
DEFAULT_CATALOG = (Path(__file__).resolve().parents[2] / "interfaces" / "drawing_job" / "examples"
                   / "surface_catalog.example.json")
API = "/api/robot/v1"


def utc_now():
    moment = datetime.now(timezone.utc)
    return moment.strftime("%Y-%m-%dT%H:%M:%S.") + f"{moment.microsecond // 1000:03d}Z"


def canonical_json(document):
    return json.dumps(document, sort_keys=True, separators=(",", ":"), ensure_ascii=False)


class UrllibTransport:
    """HTTP with ``urllib``. Retries network errors and 5xx with 1, 2, 4 ... 60 s backoff."""

    def __init__(self, base_url, token, timeout=15, retries=6, sleep=time.sleep):
        self.base_url = base_url.rstrip("/")
        self.token = token
        self.timeout = timeout
        self.retries = retries
        self.sleep = sleep

    def request(self, method, path, body=None):
        data = None if body is None else json.dumps(body).encode("utf-8")
        headers = {"Authorization": f"Bearer {self.token}", "Accept": "application/json"}
        if data is not None:
            headers["Content-Type"] = "application/json"
        delay = 1
        for attempt in range(self.retries + 1):
            request = urllib.request.Request(self.base_url + path, data=data, method=method, headers=headers)
            try:
                with urllib.request.urlopen(request, timeout=self.timeout) as response:
                    return response.status, _parse(response.read())
            except urllib.error.HTTPError as error:
                if error.code < 500 or attempt == self.retries:
                    return error.code, _parse(error.read())
            except (urllib.error.URLError, TimeoutError, ConnectionError) as error:
                if attempt == self.retries:
                    raise RuntimeError(f"{method} {path} failed: {error}") from error
            self.sleep(delay)
            delay = min(60, delay * 2)
        raise RuntimeError("unreachable")


def _parse(raw):
    if not raw:
        return None
    try:
        return json.loads(raw)
    except ValueError:
        return {"raw": raw.decode("utf-8", "replace")}


class FakeRobot:
    """Drives the robot API like the bridge would.

    ``transport.request(method, path, body)`` returns ``(status, json)``. The
    tests pass a Flask test-client transport; the command line uses urllib.
    ``on_state(job_id, state)`` is called after each event is accepted.
    """

    def __init__(self, transport, catalog, *, parts=2, outcome="complete", step_delay=0.0,
                 sleep=time.sleep, log=print, on_state=None, session="mock"):
        self.transport = transport
        self.catalog = catalog
        self.parts = parts
        self.outcome = outcome
        self.step_delay = step_delay
        self.sleep = sleep
        self.log = log
        self.on_state = on_state or (lambda job_id, state: None)
        self.session = session
        self.seq = {}
        self.inbox = {}
        self.active_job_id = None

    # -- API calls -----------------------------------------------------------

    def call(self, method, path, body=None):
        return self.transport.request(method, API + path, body)

    def put_catalog(self):
        status, data = self.call("PUT", "/catalog", self.catalog)
        if status != 204:
            raise RuntimeError(f"catalog upload failed: HTTP {status} {data}")
        self.log(f"catalog {self.catalog['catalog_version']} uploaded")

    def heartbeat(self):
        status, data = self.call("POST", "/heartbeat", {
            "robot_id": self.catalog["robot_id"],
            "sent_at": utc_now(),
            "bridge_version": BRIDGE_VERSION,
            "accepts": {"drawing_job": [1]},
            "catalog_version": self.catalog["catalog_version"],
            "session": self.session,
            "contact_enabled": False,
            "active_job_id": self.active_job_id,
            "inbox_count": len(self.inbox),
        })
        if status != 200:
            raise RuntimeError(f"heartbeat failed: HTTP {status} {data}")
        return set(data["cancel_job_ids"])

    def poll(self):
        status, data = self.call("GET", "/jobs/next")
        if status == 204:
            return None
        if status != 200:
            raise RuntimeError(f"jobs/next failed: HTTP {status} {data}")
        return data

    def ack(self, job_id, lease_id, result, reason=""):
        status, data = self.call("POST", f"/jobs/{job_id}/ack",
                                 {"lease_id": lease_id, "result": result, "reason": reason})
        if status != 204:
            raise RuntimeError(f"ack failed: HTTP {status} {data}")

    def send(self, job_id, state, detail="", **fields):
        seq = self.seq.get(job_id, 0) + 1
        event = {"seq": seq, "at": utc_now(), "state": state, "detail": detail}
        event.update({key: value for key, value in fields.items() if value is not None})
        status, data = self.call("POST", f"/jobs/{job_id}/events", {"events": [event]})
        if status != 204:
            raise RuntimeError(f"event {state} (seq {seq}) failed: HTTP {status} {data}")
        self.seq[job_id] = seq
        where = f" part {fields['part']}/{fields['parts']}" if fields.get("part") and fields.get("parts") else ""
        self.log(f"  {job_id}: {state}{where}")
        self.on_state(job_id, state)
        if self.step_delay:
            self.sleep(self.step_delay)

    # -- Job checks (a small subset of the real bridge's) -------------------

    def check_job(self, job):
        problems = []
        if job.get("format") != "pinchy.drawing_job" or job.get("version") != 1:
            problems.append("unknown format or version")
        body = {key: value for key, value in job.items() if key != "content_sha256"}
        if hashlib.sha256(canonical_json(body).encode("utf-8")).hexdigest() != job.get("content_sha256"):
            problems.append("content_sha256 mismatch")
        target = job.get("target", {})
        if target.get("catalog_version") != self.catalog["catalog_version"]:
            problems.append("catalog_version mismatch")
        patch = next((p for p in self.catalog["patches"] if p["patch_id"] == target.get("patch_id")), None)
        if patch is None or not patch["enabled"]:
            problems.append("patch not available")
        elif list(patch["extent_mm"]) != list(job.get("extent_mm", [])):
            problems.append("extent_mm mismatch")
        return problems

    # -- One job, start to finish ------------------------------------------

    def cancelled(self, job_id):
        return job_id in self.heartbeat()

    def run_job(self, lease):
        """Ack the leased job and replay its events. Returns the final state."""
        job = lease["job"]
        job_id = job["job_id"]
        problems = self.check_job(job)
        if problems or self.outcome == "reject":
            reason = "; ".join(problems) or "rejected by the fake robot"
            self.ack(job_id, lease["lease_id"], "rejected", reason)
            self.log(f"{job_id}: rejected ({reason})")
            return "rejected"
        already_had = job_id in self.inbox
        self.ack(job_id, lease["lease_id"], "received")
        if already_had:
            self.log(f"{job_id}: delivered again, acked again")
            return "received"
        self.inbox[job_id] = job
        self.log(f"{job_id}: received '{job['title']}' ({job['stats']['point_count']} points)")

        parts = self.parts
        self.send(job_id, "converted", f"Converted into {parts} part{'s' if parts != 1 else ''}.", parts=parts)
        self.send(job_id, "awaiting_operator", "In the operator's inbox.", part=1, parts=parts, progress=0)
        if self.cancelled(job_id):
            self.send(job_id, "cancelled", "Dropped from the inbox after a cancel.")
            del self.inbox[job_id]
            return "cancelled"
        if self.outcome == "skip":
            self.send(job_id, "skipped", "The operator skipped it.")
            del self.inbox[job_id]
            return "skipped"

        self.active_job_id = job_id
        try:
            for part in range(1, parts + 1):
                done = (part - 1) / parts
                if part > 1:
                    self.send(job_id, "awaiting_operator", f"Part {part - 1} done.", part=part, parts=parts,
                              progress=done)
                self.send(job_id, "planning", f"Planning part {part}.", part=part, parts=parts, progress=done)
                if self.outcome == "plan_fail":
                    self.send(job_id, "plan_failed", "No collision-free path (fake).", part=part, parts=parts,
                              progress=done)
                    self.send(job_id, "failed", "The operator gave up.", part=part, parts=parts, progress=done)
                    return "failed"
                self.send(job_id, "executing", f"Drawing part {part}.", part=part, parts=parts, progress=done)
            self.send(job_id, "completed", "All parts drawn.", part=parts, parts=parts, progress=1)
            return "completed"
        finally:
            self.active_job_id = None
            self.inbox.pop(job_id, None)

    def run(self, poll_interval=5.0, max_jobs=1, wait_s=None):
        """Upload the catalog, then heartbeat and poll until ``max_jobs`` jobs
        are done (``None``: forever) or ``wait_s`` passes without a job."""
        self.put_catalog()
        results = []
        idle_since = time.monotonic()
        while max_jobs is None or len(results) < max_jobs:
            self.heartbeat()
            lease = self.poll()
            if lease is None:
                if wait_s is not None and time.monotonic() - idle_since > wait_s:
                    self.log("no job arrived; giving up")
                    break
                self.sleep(poll_interval)
                continue
            results.append(self.run_job(lease))
            idle_since = time.monotonic()
        return results


def read_token(args):
    if args.token:
        return args.token
    if os.environ.get("PINCHY_ROBOT_TOKEN"):
        return os.environ["PINCHY_ROBOT_TOKEN"]
    if args.token_file:
        return Path(args.token_file).expanduser().read_text(encoding="utf-8").strip()
    sys.exit("Give the robot token with --token, --token-file or PINCHY_ROBOT_TOKEN.")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--url", default="http://127.0.0.1:5000", help="web server base URL")
    parser.add_argument("--token", help="robot token (prefer --token-file or PINCHY_ROBOT_TOKEN)")
    parser.add_argument("--token-file", help="file holding the robot token")
    parser.add_argument("--catalog", default=str(DEFAULT_CATALOG), help="surface_catalog JSON to upload")
    parser.add_argument("--parts", type=int, default=2, help="parts each job is 'converted' into")
    parser.add_argument("--outcome", choices=["complete", "skip", "reject", "plan_fail"], default="complete")
    parser.add_argument("--step-delay", type=float, default=1.0, help="seconds between events")
    parser.add_argument("--poll-interval", type=float, default=5.0, help="seconds between polls when idle")
    parser.add_argument("--jobs", type=int, default=1, help="jobs to process before exiting (0: forever)")
    parser.add_argument("--wait", type=float, default=None, help="give up after this many idle seconds")
    args = parser.parse_args(argv)

    catalog = json.loads(Path(args.catalog).read_text(encoding="utf-8"))
    robot = FakeRobot(UrllibTransport(args.url, read_token(args)), catalog, parts=args.parts,
                      outcome=args.outcome, step_delay=args.step_delay)
    results = robot.run(poll_interval=args.poll_interval, max_jobs=args.jobs or None, wait_s=args.wait)
    print("results:", ", ".join(results) if results else "none")
    return 0


if __name__ == "__main__":
    sys.exit(main())
