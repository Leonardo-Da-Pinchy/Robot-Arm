"""Web bridge: website ↔ local drawing-job inbox. Outbound HTTPS only.

It uploads the surface catalog, sends heartbeats, takes queued drawing jobs,
checks them, converts them into ordinary local job parts and reports events.
It never plans or moves the arm: the operator runs each part from the job
window (Plan → RViz preview → Execute), which writes the job's events.

    ros2 run pinchy_web_bridge web_bridge --server https://draw.example.org
"""
import argparse
import json
import logging
import os
import signal
import stat
import time
from datetime import datetime, timezone
from pathlib import Path

from pinchy_motion.drawing_jobs import convert
from pinchy_motion.drawing_surfaces import catalog as build_catalog, default_setup_path, read_setup

from .client import Client, Refused, Transient
from .inbox import Inbox, clean_detail, valid_job_id
from .validate import check_job, schema_errors

VERSION = '0.1.0'
HEARTBEAT_S = 10.
POLL_S = 5.
MAX_OPEN_JOBS = 5
log = logging.getLogger('pinchy_web_bridge')


def read_token(path):
    path = Path(path).expanduser()
    info = path.stat()
    if info.st_uid != os.getuid() or stat.S_IMODE(info.st_mode) & 0o077:
        raise PermissionError(f'{path} must belong to you and be readable only by you (chmod 600)')
    return path.read_text().strip()


def utc_now():
    return datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')


class Bridge:
    def __init__(self, client, inbox, setup_path, clock=time.monotonic):
        self.client, self.inbox, self.setup_path, self.clock = client, inbox, Path(setup_path), clock
        self.setup = None
        self.catalog = None
        self.setup_stamp = None
        self.catalog_sent = None
        self.next_heartbeat = self.next_poll = 0.
        self.backoff = 0.
        self.retry_at = 0.
        self.pending_cancels = set()

    # Setup and catalog -------------------------------------------------------
    def load_setup(self):
        stamp = self.setup_path.stat().st_mtime_ns
        if stamp != self.setup_stamp:
            self.setup = read_setup(self.setup_path)
            self.catalog = build_catalog(self.setup)
            errors = schema_errors(self.catalog, 'surface_catalog.v1.schema.json')
            if errors:
                raise ValueError('Generated catalog does not match the schema: ' + '; '.join(errors))
            self.setup_stamp = stamp
            log.info('Setup loaded: %s on the platform, enabled %s, catalog %s, placement %s',
                     self.setup['mounted']['object'], ', '.join(self.setup['enabled_patches']) or 'nothing',
                     self.catalog['catalog_version'], 'measured' if self.setup['platform']['verified'] else 'NOT measured')

    def upload_catalog(self):
        if self.catalog_sent == self.catalog['catalog_version']:
            return
        status, body = self.client.put_catalog(self.catalog)
        if status == 422:
            raise Refused(422, json.dumps(body)[:200])
        self.catalog_sent = self.catalog['catalog_version']
        log.info('Catalog %s uploaded', self.catalog_sent)

    # Heartbeat and cancel ----------------------------------------------------
    def heartbeat(self):
        session = self.inbox.session()
        open_jobs = self.inbox.open_jobs()
        body = dict(robot_id=self.setup['robot_id'], sent_at=utc_now(), bridge_version=VERSION, accepts={'drawing_job': [1]},
                    catalog_version=self.catalog_sent, session=session['session'], contact_enabled=False,
                    active_job_id=session.get('active_job_id'), inbox_count=len(open_jobs))
        _, answer = self.client.heartbeat(body)
        for job_id in (answer or {}).get('cancel_job_ids', []):
            if valid_job_id(job_id):
                self.pending_cancels.add(job_id)
        for job_id in sorted(self.pending_cancels):
            result = self.inbox.request_cancel(job_id)
            if result != 'pending':
                self.pending_cancels.discard(job_id)
            if result in ('cancelled', 'notice'):
                log.info('Cancel for %s: %s', job_id, 'cancelled' if result == 'cancelled' else 'already started; operator notified')

    # Jobs ----------------------------------------------------------------------
    def poll(self):
        if len(self.inbox.open_jobs()) >= MAX_OPEN_JOBS:
            return False
        status, envelope = self.client.next_job()
        if status == 204 or not envelope:
            return False
        self.receive(envelope)
        return True

    def receive(self, envelope):
        lease = envelope.get('lease_id') if isinstance(envelope, dict) else None
        job = envelope.get('job') if isinstance(envelope, dict) else None
        job_id = job.get('job_id') if isinstance(job, dict) else None
        if not isinstance(lease, str) or not valid_job_id(job_id):
            log.warning('Ignoring a delivery without a lease or a usable job ID')
            return
        new = not self.inbox.has(job_id)
        if new:
            raw = json.dumps(job, ensure_ascii=False).encode()
            errors = check_job(job, self.catalog, len(raw))
            result, reason = ('rejected', '; '.join(errors)) if errors else ('received', '')
            self.inbox.store(job_id, raw, result, reason)
            log.info('Job %s %s%s', job_id, result, (': ' + reason) if reason else '')
        # A re-delivery (lost ack or expired lease) gets the same answer, and is never converted twice.
        previous = self.inbox.ack(job_id)
        status, _ = self.client.ack(job_id, lease, previous['result'], previous['reason'])
        if status == 409:
            log.warning('Lease for %s expired before the ack; the server will offer it again', job_id)
        elif previous['result'] == 'received':
            self.inbox.confirm_ack(job_id)
        if new and previous['result'] == 'received':
            self.convert(job_id)  # if the ack failed instead, convert_pending() does this on the next pass

    def convert_pending(self):
        """Convert received jobs that have no conversion yet (after a crash or a failed ack)."""
        for job_id in self.inbox.received_jobs():
            if self.inbox.ack(job_id)['result'] == 'received' and self.inbox.state(job_id) == 'received':
                self.convert(job_id)

    def convert(self, job_id):
        try:
            result = convert(self.inbox.job(job_id), self.setup)
        except (ValueError, KeyError) as error:
            self.inbox.write_conversion(job_id, [], dict(error=clean_detail(error)))
            self.inbox.append(job_id, 'rejected', 'Could not convert the drawing: ' + str(error))
            return
        self.inbox.write_conversion(job_id, result['parts'], result['summary'])
        parts = result['summary']['parts']
        self.inbox.append(job_id, 'converted', f"{parts} part{'s' if parts != 1 else ''}, air drawing", parts=parts, progress=0.)
        self.inbox.append(job_id, 'awaiting_operator', 'Waiting for the operator to run part 1', part=1, parts=parts, progress=0.)

    def send_events(self):
        for job_id in self.inbox.received_jobs():
            folder = self.inbox.folder(job_id)
            if not self.inbox.ack(job_id).get('confirmed'):
                continue
            events = self.inbox.unsent(folder.name)
            if not events:
                continue
            try:
                status, body = self.client.events(folder.name, events[:50])
            except Refused as error:
                if error.status != 404:
                    raise
                status, body = 409, {'error': 'server does not know this job'}
            batch = events[:50]
            last = batch[-1]['seq']
            if status == 409:
                # The server stores a batch all or nothing and names the refused seq. Send what came
                # before it again on its own, then skip only that event.
                log.warning('Server refused events for %s: %s', folder.name, json.dumps(body)[:300])
                refused = body.get('seq') if isinstance(body, dict) else None
                if isinstance(refused, int) and not isinstance(refused, bool):
                    before = [e for e in batch if e['seq'] < refused]
                    if before:
                        self.client.events(folder.name, before)
                    last = min(refused, last)
            elif status == 422:
                log.warning('Server says these events are malformed for %s: %s', folder.name, json.dumps(body)[:300])
            self.inbox.mark_sent(folder.name, last)  # a refusal is final; never resend it forever

    # Loop ----------------------------------------------------------------------
    def step(self):
        """One pass. Returns seconds until the next pass is due."""
        now = self.clock()
        if now < self.retry_at:
            return self.retry_at - now
        try:
            self.load_setup()
            self.upload_catalog()
            self.convert_pending()
            self.send_events()
            if now >= self.next_heartbeat:
                self.heartbeat()
                self.next_heartbeat = now + HEARTBEAT_S
            if now >= self.next_poll:
                got = self.poll()
                self.send_events()
                self.next_poll = now if got else now + POLL_S
            self.backoff = 0.
            self.retry_at = 0.
        except Transient as error:
            self.backoff = min(60., self.backoff * 2 or 1.)
            self.retry_at = now + self.backoff
            log.warning('Server unreachable (%s); retrying in %.0f s', error, self.backoff)
        except Refused as error:
            self.backoff = min(60., self.backoff * 2 or 5.)
            self.retry_at = now + self.backoff
            log.error('Server refused a request (%s); retrying in %.0f s', error, self.backoff)
        return max(.2, min(self.next_heartbeat, self.next_poll, self.retry_at or 1e18) - self.clock())


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--server', default=os.environ.get('PINCHY_WEB_SERVER'), help='website base URL (https://...)')
    parser.add_argument('--token-file', default='~/.config/pinchy/web_bridge.token')
    parser.add_argument('--setup', default=str(default_setup_path()), help='drawing setup JSON (default: %(default)s)')
    parser.add_argument('--inbox', default=None, help='inbox folder (default: ~/pinchy_inbox or PINCHY_INBOX)')
    parser.add_argument('--allow-insecure-localhost', action='store_true', help='allow http:// to this computer, for local tests')
    parser.add_argument('--once', action='store_true', help='one pass, then exit (tests)')
    from rclpy.utilities import remove_ros_args
    import sys
    args = parser.parse_args(remove_ros_args(sys.argv if argv is None else argv)[1:])
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    if not args.server:
        parser.error('--server (or PINCHY_WEB_SERVER) is required')
    try:
        bridge = Bridge(Client(args.server, read_token(args.token_file), args.allow_insecure_localhost), Inbox(args.inbox), args.setup)
        bridge.load_setup()
    except (OSError, ValueError) as error:
        log.error('%s', error)
        return 1
    running = [True]
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: running.__setitem__(0, False))
    log.info('Bridge %s → %s, inbox %s', VERSION, bridge.client.base, bridge.inbox.root)
    while running[0]:
        try:
            wait = bridge.step()
        except (OSError, ValueError) as error:  # bad setup file and similar: keep running, say why
            log.error('%s', error)
            bridge.retry_at = bridge.clock() + 10.
            wait = 10.
        if args.once:
            break
        end = time.monotonic() + wait
        while running[0] and time.monotonic() < end:
            time.sleep(min(.2, end - time.monotonic()) if end > time.monotonic() else 0)
    return 0
