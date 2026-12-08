#!/usr/bin/env python3
"""Reload only a launch-owned, read-only platform tracker; keep parent lifetime."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time


def identity(pid):
    try:
        fields=Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()
        return None if fields[0]=='Z' else fields[19]
    except FileNotFoundError:return None


def supervise(path):
    data=json.loads(path.read_text())
    if identity(data['parent_pid'])!=data['parent_identity']:return
    with Path(data['log']).open('a') as log:
        child=subprocess.Popen(data['argv'],stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        data.update(tracker_pid=child.pid,supervisor_pid=os.getpid());path.write_text(json.dumps(data,indent=2)+'\n')
        try:
            while child.poll() is None and identity(data['parent_pid'])==data['parent_identity']:time.sleep(.5)
        finally:
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGINT)
                try:child.wait(timeout=8)
                except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGTERM);child.wait(timeout=5)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--pid',type=int);group.add_argument('--supervise',type=Path)
    args=parser.parse_args()
    if args.supervise:return supervise(args.supervise)
    proc=Path(f'/proc/{args.pid}');argv=[s.decode() for s in proc.joinpath('cmdline').read_bytes().split(b'\0') if s]
    root=Path(__file__).resolve().parents[1]
    if len(argv)<2 or argv[1]!=str(root/'install/pinchy_perception/lib/pinchy_perception/platform_tracker'):
        raise ValueError('Refusing to reload anything except this workspace platform_tracker')
    fields=proc.joinpath('stat').read_text().rsplit(')',1)[1].split();parent=int(fields[1])
    parent_argv=Path(f'/proc/{parent}/cmdline').read_bytes()
    parent_args=[x.decode() for x in parent_argv.split(b'\0') if x]
    if len(parent_args)==4 and parent_args[1]==str(Path(__file__).resolve()) and parent_args[2]=='--supervise':
        prior=json.loads(Path(parent_args[3]).read_text())
        if prior.get('tracker_pid')!=args.pid or identity(prior['parent_pid'])!=prior['parent_identity']:
            raise ValueError('Tracker supervisor no longer matches the original launch')
        parent=prior['parent_pid']
        parent_argv=Path(f'/proc/{parent}/cmdline').read_bytes()
    if b'planning.launch.py' not in parent_argv and b'platform_tracking.launch.py' not in parent_argv:
        raise ValueError('Expected an active planning/perception launch parent')
    env=dict(s.decode().split('=',1) for s in proc.joinpath('environ').read_bytes().split(b'\0') if b'=' in s)
    fd,name=tempfile.mkstemp(prefix='pinchy-tracker-reload-',suffix='.json');os.close(fd);path=Path(name)
    data=dict(argv=argv,parent_pid=parent,parent_identity=identity(parent),log=name+'.log')
    path.write_text(json.dumps(data,indent=2)+'\n')
    old_identity=identity(args.pid);os.kill(args.pid,signal.SIGINT)
    deadline=time.monotonic()+10
    while identity(args.pid)==old_identity and time.monotonic()<deadline:time.sleep(.1)
    if identity(args.pid)==old_identity:raise RuntimeError('Tracker did not stop; refusing a second camera owner')
    with Path(data['log']).open('a') as log:
        process=subprocess.Popen([argv[0],str(Path(__file__).resolve()),'--supervise',str(path)],env=env,
                                 stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    print(json.dumps(dict(supervisor_pid=process.pid,state_file=str(path),log=data['log'],hardware_stack_restarted=False)))


if __name__=='__main__':main()
