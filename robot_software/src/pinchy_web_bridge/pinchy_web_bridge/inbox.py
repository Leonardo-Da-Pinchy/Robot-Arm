"""The local drawing-job inbox shared by the web bridge and the job window.

    ~/pinchy_inbox/                (PINCHY_INBOX overrides)
      session.json                 written by the job window: mock/hardware, active job
      JOB_ID/
        drawing_job.json           exactly as received; read-only
        ack.json                   the ack sent for it (received or rejected, reason)
        conversion.json            converter summary, or the conversion error
        parts/part_N.json          ordinary local job files, one per part
        events.jsonl               append-only job events; line N has seq N
        events.sent                how many events the server has accepted
        cancel_requested           the server asked to cancel after work started

Only files are shared: the bridge never touches ROS, and the job window never
talks to the network. Every state change is checked against the job state
machine in website/PLAN.md before it is written.
"""
import fcntl
import json
import os
import re
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path

JOB_ID = re.compile(r'[A-Za-z0-9_.-]{1,64}')
TERMINAL = {'rejected', 'cancelled', 'skipped', 'failed', 'completed'}
TRANSITIONS = {
    'received': {'converted', 'rejected'},
    'converted': {'awaiting_operator'},
    'awaiting_operator': {'planning', 'skipped', 'cancelled'},
    'planning': {'planning', 'executing', 'plan_failed'},
    'plan_failed': {'awaiting_operator', 'failed'},
    'executing': {'awaiting_operator', 'completed', 'stopped'},
    'stopped': {'awaiting_operator', 'failed'},
}
SESSION_STALE_S = 15.
_PATH = re.compile(r'(?:[A-Za-z]:)?(?:[/\\][\w.~-]+){2,}')


def now():
    return datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z'


def clean_detail(text):
    """At most 300 characters, one line, with file paths removed."""
    return _PATH.sub('<path>', ' '.join(str(text).split()))[:300]


def valid_job_id(job_id):
    return isinstance(job_id, str) and bool(JOB_ID.fullmatch(job_id)) and job_id not in ('.', '..')


def _write_atomic(path, text, mode=0o644):
    path = Path(path)
    handle, temporary = tempfile.mkstemp(dir=path.parent, prefix='.' + path.name + '.')
    try:
        with os.fdopen(handle, 'w') as stream:
            stream.write(text)
            stream.flush()
            os.fsync(stream.fileno())
        os.chmod(temporary, mode)
        os.replace(temporary, path)
    except BaseException:
        Path(temporary).unlink(missing_ok=True)
        raise


class Inbox:
    def __init__(self, root=None, create=True):
        self.root = Path(root or os.environ.get('PINCHY_INBOX') or Path.home() / 'pinchy_inbox')
        if create:
            self.root.mkdir(parents=True, exist_ok=True)
        elif not self.root.is_dir():
            raise FileNotFoundError(f'No inbox at {self.root}; start the web bridge once to create it')

    def folder(self, job_id):
        if not valid_job_id(job_id):
            raise ValueError('Invalid job ID')
        return self.root / job_id

    # Receiving ---------------------------------------------------------------
    def has(self, job_id):
        return valid_job_id(job_id) and (self.folder(job_id) / 'ack.json').exists()

    def ack(self, job_id):
        return json.loads((self.folder(job_id) / 'ack.json').read_text())

    def store(self, job_id, raw, result, reason=''):
        """Write a delivered job once. Returns False if it was already stored."""
        folder = self.folder(job_id)
        if folder.exists():
            return False
        staging = Path(tempfile.mkdtemp(dir=self.root, prefix='.incoming-'))
        try:
            if result == 'received':
                (staging / 'drawing_job.json').write_bytes(raw)
                os.chmod(staging / 'drawing_job.json', 0o444)
                (staging / 'events.jsonl').touch()
            _write_atomic(staging / 'ack.json', json.dumps(dict(result=result, reason=clean_detail(reason), at=now())))
            os.rename(staging, folder)
        except BaseException:
            for item in sorted(staging.rglob('*'), reverse=True):
                item.chmod(0o644) if item.is_file() else None
                item.unlink() if item.is_file() else item.rmdir()
            staging.rmdir()
            raise
        return True

    def confirm_ack(self, job_id):
        """The server accepted the ack; only now may this job's events be sent."""
        data = self.ack(job_id)
        if not data.get('confirmed'):
            data['confirmed'] = True
            _write_atomic(self.folder(job_id) / 'ack.json', json.dumps(data))

    def received_jobs(self):
        return sorted(f.name for f in self.root.iterdir() if f.is_dir() and valid_job_id(f.name)
                      and (f / 'events.jsonl').exists() and (f / 'ack.json').exists())

    def job(self, job_id):
        return json.loads((self.folder(job_id) / 'drawing_job.json').read_text())

    def write_conversion(self, job_id, parts, summary):
        folder = self.folder(job_id) / 'parts'
        folder.mkdir(exist_ok=True)
        for number, part in enumerate(parts, start=1):
            _write_atomic(folder / f'part_{number}.json', json.dumps(part, indent=2) + '\n')
        _write_atomic(self.folder(job_id) / 'conversion.json', json.dumps(summary, indent=2) + '\n')

    def conversion(self, job_id):
        path = self.folder(job_id) / 'conversion.json'
        return json.loads(path.read_text()) if path.exists() else None

    def part_path(self, job_id, number):
        return self.folder(job_id) / 'parts' / f'part_{int(number)}.json'

    # Events ------------------------------------------------------------------
    def events(self, job_id):
        path = self.folder(job_id) / 'events.jsonl'
        if not path.exists():
            return []
        return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]

    def state(self, job_id):
        if not (self.folder(job_id) / 'events.jsonl').exists():
            return self.ack(job_id)['result'] if self.has(job_id) else None
        events = self.events(job_id)
        return events[-1]['state'] if events else 'received'

    def append(self, job_id, state, detail='', part=None, parts=None, progress=None):
        """Append one checked state change; returns the event, or None for a repeated 'planning'."""
        path = self.folder(job_id) / 'events.jsonl'
        if not path.exists():
            raise ValueError('Job was not received')
        with open(path, 'a+') as stream:
            fcntl.flock(stream, fcntl.LOCK_EX)
            stream.seek(0)
            events = [json.loads(line) for line in stream.read().splitlines() if line.strip()]
            current = events[-1]['state'] if events else 'received'
            if state not in TRANSITIONS.get(current, set()):
                raise ValueError(f'Job {job_id} cannot go from {current} to {state}')
            if state == current:
                return None
            if state == 'cancelled' and any(e['state'] == 'planning' for e in events):
                raise ValueError('Job work has started; it can no longer be cancelled')
            event = dict(seq=len(events) + 1, at=now(), state=state, detail=clean_detail(detail))
            for key, value in (('part', part), ('parts', parts), ('progress', progress)):
                if value is not None:
                    event[key] = value
            stream.write(json.dumps(event) + '\n')
            stream.flush()
            os.fsync(stream.fileno())
            return event

    def unsent(self, job_id):
        sent_path = self.folder(job_id) / 'events.sent'
        sent = int(sent_path.read_text()) if sent_path.exists() else 0
        return self.events(job_id)[sent:]

    def mark_sent(self, job_id, seq):
        _write_atomic(self.folder(job_id) / 'events.sent', str(int(seq)))

    # Parts and progress ------------------------------------------------------
    def parts_done(self, job_id):
        done, previous = set(), None
        for event in self.events(job_id):
            if previous and previous['state'] == 'executing' and event['state'] in ('awaiting_operator', 'completed'):
                done.add(previous.get('part'))
            previous = event
        return done

    def next_part(self, job_id):
        summary = self.conversion(job_id) or {}
        remaining = [n for n in range(1, summary.get('parts', 0) + 1) if n not in self.parts_done(job_id)]
        return remaining[0] if remaining else None

    def open_jobs(self):
        """Jobs waiting for, or in the hands of, the operator; oldest first."""
        jobs = []
        for folder in self.root.iterdir():
            if folder.is_dir() and valid_job_id(folder.name) and (folder / 'events.jsonl').exists():
                state = self.state(folder.name)
                if state not in TERMINAL and state not in ('received', 'converted'):
                    jobs.append((self.ack(folder.name)['at'], folder.name))
        return [job_id for _, job_id in sorted(jobs)]

    # Cancel ------------------------------------------------------------------
    def request_cancel(self, job_id):
        """Cancel before planning; otherwise leave a notice for the operator. Returns what happened."""
        if not self.has(job_id) or not (self.folder(job_id) / 'events.jsonl').exists():
            return 'unknown'
        state = self.state(job_id)
        if state in TERMINAL:
            return state
        try:
            if state in ('received', 'converted'):
                return 'pending'  # the bridge cancels it once conversion has finished
            self.append(job_id, 'cancelled', 'Cancelled from the website before the operator started it')
            return 'cancelled'
        except ValueError:
            (self.folder(job_id) / 'cancel_requested').touch()
            return 'notice'

    def cancel_requested(self, job_id):
        return (self.folder(job_id) / 'cancel_requested').exists()

    # Session -----------------------------------------------------------------
    def write_session(self, session, active_job_id=None, contact_enabled=False):
        _write_atomic(self.root / 'session.json', json.dumps(dict(session=session, active_job_id=active_job_id,
            contact_enabled=bool(contact_enabled), at=time.time())))

    def session(self):
        try:
            data = json.loads((self.root / 'session.json').read_text())
            if time.time() - float(data['at']) > SESSION_STALE_S or data.get('session') not in ('mock', 'hardware'):
                raise ValueError
            return data
        except (OSError, ValueError, KeyError, TypeError):
            return dict(session='offline', active_job_id=None, contact_enabled=False)
