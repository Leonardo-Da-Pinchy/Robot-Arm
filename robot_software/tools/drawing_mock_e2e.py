#!/usr/bin/python3
"""Mock end-to-end check (PLAN.md M9): website → bridge → inbox → plan → mock execute → website.

MOCK ONLY: refuses to run unless the motion server reports hardware=false.
Start these first:
  1. the website (any URL; http://127.0.0.1 only for a local test server),
  2. the mock session with the drawing scene:
       ros2 run pinchy_web_bridge drawing_scene --out ~/pinchy_inbox/drawing_scene.yaml
       ros2 launch pinchy_moveit_config mock_motion.launch.py scene:=$HOME/pinchy_inbox/drawing_scene.yaml
  3. the bridge: ros2 run pinchy_web_bridge web_bridge --server URL ...
Then:
  tools/drawing_mock_e2e.py --server URL

It submits a drawing as the browser does, waits for the bridge to put it in the
inbox, and for each part plans (PlanJob) and executes (pose execute) exactly
as the job window does, writing the same inbox events. It prints the website's
status timeline. With the job window open, do the same by hand with its
Website drawings row instead.
"""
import argparse
import json
import math
import subprocess
import sys
import threading
import time
from urllib.request import Request, urlopen

from pinchy_motion.drawing_surfaces import PATCHES
from pinchy_web_bridge.inbox import Inbox


def http(method, url, body=None):
    data = None if body is None else json.dumps(body).encode()
    request = Request(url, data=data, method=method, headers={'Content-Type': 'application/json', 'Accept': 'application/json'})
    with urlopen(request, timeout=10) as response:
        return response.status, json.loads(response.read() or b'null')


def smiley(width_px, height_px):
    cx, cy, r = width_px / 2, height_px / 2, min(width_px, height_px) * .3
    mouth = [[round(cx + r * .7 * math.cos(a), 1), round(cy + r * .7 * math.sin(a), 1)] for a in [i * math.pi / 12 for i in range(1, 12)]]
    return [[[cx - r * .4, cy - r * .5], [cx - r * .4, cy - r * .2]], [[cx + r * .4, cy - r * .5], [cx + r * .4, cy - r * .2]], mouth]


def ros(*command, timeout):
    return subprocess.run(['ros2', 'run', *command], capture_output=True, text=True, timeout=timeout)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--server', required=True)
    parser.add_argument('--inbox', default=None)
    parser.add_argument('--patch', default='plane_45_deg.slope')
    parser.add_argument('--title', default='Mock end-to-end smiley')
    args = parser.parse_args()
    base = args.server.rstrip('/')
    inbox = Inbox(args.inbox, create=False)
    active = [None]

    def session():  # what the job window writes while it is open
        while True:
            inbox.write_session('mock', active[0])
            time.sleep(5)
    threading.Thread(target=session, daemon=True).start()

    status = ros('pinchy_motion', 'pose', 'status', timeout=30)
    if '"hardware": false' not in status.stdout.replace("'", '"'):
        print('Refusing: the motion server is not a mock session (or is not running).\n' + status.stdout[-500:], file=sys.stderr)
        return 2

    deadline = time.monotonic() + 60
    while True:
        _, public = http('GET', base + '/api/status')
        if public.get('catalog_version') and public.get('robot', {}).get('online'):
            break
        if time.monotonic() > deadline:
            print('No catalog or robot heartbeat on the website after 60 s; is the bridge running?', file=sys.stderr)
            return 2
        time.sleep(2)
    extent = PATCHES[args.patch]['extent_mm']
    width = 500
    height = round(width * extent[1] / extent[0])
    code, made = http('POST', base + '/api/jobs', dict(catalog_version=public['catalog_version'], patch_id=args.patch,
                                                       title=args.title, canvas_px=[width, height], strokes=smiley(width, height)))
    job_id, status_url = made['job_id'], made['status_url']
    active[0] = job_id
    print(f'Submitted {job_id} ({code}); status page {status_url}', flush=True)

    deadline = time.monotonic() + 90
    while not (inbox.has(job_id) and inbox.state(job_id) == 'awaiting_operator'):
        if time.monotonic() > deadline:
            print('The bridge did not deliver the job to the inbox within 90 s', file=sys.stderr)
            return 1
        time.sleep(1)
    summary = inbox.conversion(job_id)
    print('In the inbox:', json.dumps(summary), flush=True)

    for part in range(1, summary['parts'] + 1):
        meta = dict(part=part, parts=summary['parts'])
        inbox.append(job_id, 'planning', f"Planning part {part} of {summary['parts']}", **meta)
        began = time.monotonic()
        planned = ros('pinchy_jobs', 'job', 'plan', str(inbox.part_path(job_id, part)), timeout=960)
        result = json.loads(planned.stdout[planned.stdout.index('{'):planned.stdout.rindex('}') + 1]) if '{' in planned.stdout else {}
        print(f"Part {part}: plan {'ok' if result.get('success') else 'FAILED'} in {time.monotonic() - began:.0f} s, "
              f"trajectory {result.get('duration_s', 0):.1f} s. {result.get('message', planned.stderr)[:200]}", flush=True)
        if not result.get('success'):
            inbox.append(job_id, 'plan_failed', result.get('message', 'Planning failed'), **meta)
            inbox.append(job_id, 'failed', 'Mock end-to-end check stopped', **meta)
            break
        inbox.append(job_id, 'executing', f"Drawing part {part} of {summary['parts']}", **meta)
        executed = ros('pinchy_motion', 'pose', 'execute', result['plan_id'], timeout=200)
        print(f'Part {part}: execute rc={executed.returncode}: {executed.stdout.strip()[-200:]}', flush=True)
        if executed.returncode:
            inbox.append(job_id, 'stopped', executed.stdout.strip()[-200:] or 'Execution failed', **meta)
            inbox.append(job_id, 'failed', 'Mock end-to-end check stopped', **meta)
            break
        if part == summary['parts']:
            inbox.append(job_id, 'completed', 'All parts drawn', progress=1., **meta)
        else:
            inbox.append(job_id, 'awaiting_operator', f"Part {part} of {summary['parts']} done", progress=round(part / summary['parts'], 4), **meta)

    time.sleep(12)  # let the bridge send the last events
    _, view = http('GET', base + status_url.replace('/jobs/', '/api/jobs/', 1))
    print('\nWebsite status:', view['state'], '| part', view.get('part'), 'of', view.get('parts'), '| progress', view.get('progress'))
    for event in view['events']:
        print(f"  {event.get('at', '')}  {event.get('source', ''):6s} {event['state']:18s} {event.get('detail', '')}")
    return 0 if view['state'] == 'completed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
