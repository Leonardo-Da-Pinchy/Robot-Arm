#!/usr/bin/env python3
"""Powered fine tuning while the existing GuidedStartup owns the bus.

Only invoked after all startup holds. Not a second controller or ROS handoff.
"""
import copy,math,statistics
from calibrate import JOINTS,CONFIG_KEYS,TICK,adjust_zero,now


class AdjustmentRejected(ValueError):
    pass

def capture_powered(startup,servo_id,abort=lambda:None):
    states=[]
    for i in range(5):
        abort()
        startup.monitor();state=startup.state(servo_id,full=True)
        if state['torque']!=1:raise RuntimeError('Selected joint lost its powered hold')
        if states and any(state[k]!=states[0][k] for k in CONFIG_KEYS):raise ValueError('Servo configuration changed during capture')
        states.append(state)
        if i<4:startup.sleep(.06)
    ticks=[s['position'] for s in states]
    if max(ticks)-min(ticks)>4:raise AdjustmentRejected('Hold this joint still; encoder moved more than four ticks')
    return dict(position=int(statistics.median(ticks)),samples=ticks,configuration={k:states[-1][k] for k in CONFIG_KEYS},captured_at=now())


def corrected_profile(startup,servo_id,sample,anchor=None):
    """Build a candidate first. Ordinary endpoints retained; native wrist rebased."""
    result=copy.deepcopy(startup.profile);name=JOINTS[servo_id];joint=result['joints'][name]
    if not joint.get('unwrapped'):
        adjust_zero(result,servo_id,sample)
    else:
        if name!='wrist_roll':raise ValueError('Only wrist roll may use native multi-turn zero refinement')
        if startup.zero_targets.get(servo_id) is None:raise ValueError('Wrist has no startup zero anchor')
        delta=sample['position']-(startup.zero_targets[servo_id] if anchor is None else anchor)
        if abs(delta)*TICK>math.radians(10):raise ValueError('Wrist zero correction exceeds 10 degrees; retain the definite untwisted reference')
        if max(abs(joint['min_radians']+math.radians(200)),abs(joint['max_radians']-math.radians(200)))>1e-8:raise ValueError('Expected the reviewed +/-200 degree wrist profile')
        shift=sample['position']-joint['zero_tick'];low=joint['min_tick']+shift;high=joint['max_tick']+shift
        if low < -32767 or high>32767:raise ValueError('Native wrist counter cannot contain the full software interval')
        observation=result['observations'][name]
        observation.setdefault('zero_adjustments',[]).append(dict(previous_zero=copy.deepcopy(observation['zero']),previous_bounds={k:joint[k] for k in ('min_tick','max_tick','min_radians','max_radians')},new_zero_tick=sample['position'],native_anchor_correction_ticks=delta,captured_at=sample['captured_at']))
        observation['zero']=dict(sample,pose='Fine-tuned definite untwisted native wrist zero')
        for key in ('safe_position_1','safe_position_2','limit_lower','limit_upper'):
            if key in observation:observation[key]['angle_radians']=joint['direction']*(observation[key]['position']-sample['position'])*TICK
        joint.update(zero_tick=sample['position'],min_tick=low,max_tick=high,unwrap_zero_confirmed=False)
        result.update(calibration_confirmed=False,updated_at=now())
    from start_arm import validate_profile
    validate_profile(result)
    return result



def set_target(startup,servo_id,target,anchor):
    """One bounded native tick at a time, through the existing startup owner."""
    startup.monitor();joint=startup.profile['joints'][JOINTS[servo_id]]
    angle=joint['direction']*(target-anchor)*TICK
    if abs(angle)>math.radians(10)+1e-12:raise AdjustmentRejected('Fine tuning is limited to 10 degrees from the saved zero')
    shift=anchor-joint['zero_tick'] if joint.get('unwrapped') else 0
    if not joint['min_tick']+shift<=target<=joint['max_tick']+shift or not joint['min_radians']-1e-12<=angle<=joint['max_radians']+1e-12:raise AdjustmentRejected('Nudge would exceed saved joint limits')
    current=startup.zero_targets[servo_id]
    if abs(target-current)!=1:raise AdjustmentRejected('Fine tuner sends one native encoder tick per command')
    if not (-32767<=target<=32767 if joint.get('unwrapped') else 0<=target<=4095):raise AdjustmentRejected('Nudge would cross the supported encoder representation')
    from start_arm import STARTUP_SERVO_SPEED,STARTUP_SERVO_ACCELERATION
    startup.call(servo_id,'move',target,min(STARTUP_SERVO_SPEED,startup.profile['speed']),min(STARTUP_SERVO_ACCELERATION,startup.profile['acceleration']))
    if startup.call(servo_id,'word',42)!=target:raise RuntimeError('Fine-tune target readback failed')
    startup.zero_targets[servo_id]=target;startup.zero_verified=False;startup.sleep(.04);startup.monitor()


def goto_offset(startup,servo_id,degrees,anchor,abort=lambda:None):
    if not math.isfinite(degrees) or abs(degrees)>10:raise AdjustmentRejected('Enter a finite offset between -10 and +10 degrees')
    joint=startup.profile['joints'][JOINTS[servo_id]];target=anchor+joint['direction']*round(math.radians(degrees)/TICK)
    # Reject the requested endpoint before sending any intermediate command.
    angle=joint['direction']*(target-anchor)*TICK;shift=anchor-joint['zero_tick'] if joint.get('unwrapped') else 0
    if abs(angle)>math.radians(10)+1e-12 or not joint['min_tick']+shift<=target<=joint['max_tick']+shift or not joint['min_radians']<=angle<=joint['max_radians']:raise AdjustmentRejected('Requested offset exceeds the fine-tune/saved range')
    while startup.zero_targets[servo_id]!=target:
        abort()
        current=startup.zero_targets[servo_id];set_target(startup,servo_id,current+(1 if target>current else -1),anchor)


class Keys:
    """Immediate keys, coalesced repeats and priority abort; holds keep monitoring."""
    def __init__(self):self.fd=None;self.original=None;self.pending=[];self.tail=''
    def __enter__(self):
        import sys,termios,tty
        if not sys.stdin.isatty():raise ValueError('Fine tuning needs an interactive terminal for single-key nudges')
        self.fd=sys.stdin.fileno();self.original=termios.tcgetattr(self.fd);tty.setcbreak(self.fd,termios.TCSANOW);return self
    def __exit__(self,*unused):
        import termios
        termios.tcsetattr(self.fd,termios.TCSADRAIN,self.original)
    @staticmethod
    def tokens(data):
        import re
        result=[];i=0
        while i<len(data):
            if data[i]=='\x1b':
                match=re.match(r'\x1b(?:\[[0-?]*[ -/]*[@-~]|O[@-~])',data[i:])
                sequence=match.group(0) if match else data[i:i+1];i+=len(sequence);key={'\x1b[D':'-','\x1b[C':'+','\x1bOD':'-','\x1bOC':'+'}.get(sequence,'escape')
            else:key=data[i];i+=1
            # Key-repeat must not queue seconds of motion after key release.
            if key in ('+','-','a','d','=') and result and result[-1]==key:continue
            result.append(key)
        return result
    def poll_abort(self):
        import os,re,select
        if select.select([self.fd],[],[],0)[0]:
            data=os.read(self.fd,4096)
            if not data:raise EOFError()
            text=self.tail+data.decode(errors='replace');self.tail=''
            unfinished=re.search(r'\x1b(?:\[[0-?]*[ -/]*|O)?$',text)
            if unfinished:self.tail=unfinished.group(0);text=text[:unfinished.start()]
            for key in self.tokens(text):
                if key in ('+','-','a','d','=') and self.pending and self.pending[-1]==key:continue
                self.pending.append(key)
        if any(key in ('q','Q','\x03') for key in self.pending):self.pending.clear();raise KeyboardInterrupt()
    def get(self,monitor):
        import select
        while True:
            monitor();self.poll_abort()
            if self.pending:return self.pending.pop(0)
            select.select([self.fd],[],[],.05)
    def number(self,ask,monitor):
        import termios,tty
        termios.tcsetattr(self.fd,termios.TCSADRAIN,self.original)
        # Preserve numeric type-ahead already read with the 'g' key.
        if self.pending and hasattr(ask,'buffer'):
            ask.buffer=''.join(self.pending)+ask.buffer;self.pending=[]
        try:
            answer=ask('Offset in degrees from this joint\'s prior zero (e.g. -0.5; Enter cancels):',monitor)
            if getattr(ask,'buffer',''):
                self.pending.extend(self.tokens(ask.buffer));ask.buffer=''
            self.poll_abort();return answer
        finally:tty.setcbreak(self.fd,termios.TCSANOW)


def tune(startup,servo_id,ask,save,key_factory=Keys,output=print):
    if set(startup.held)!=set(JOINTS):raise ValueError('All six startup holds are required for the fine tuner')
    joint=startup.profile['joints'][JOINTS[servo_id]];anchor=joint['zero_tick']
    if joint.get('unwrapped'):anchor+=4096*round((startup.zero_targets[servo_id]-anchor)/4096)

    def status():
        measured=startup.state(servo_id)['position'];goal=startup.zero_targets[servo_id];output(f'Offset: commanded {joint["direction"]*(goal-anchor)*TICK*180/math.pi:+.3f} deg; measured {joint["direction"]*(measured-anchor)*TICK*180/math.pi:+.3f} deg')
    with key_factory() as keys:
        output(f'ID {servo_id} {JOINTS[servo_id]}: LEFT/a/- and RIGHT/d/+ move one tick ({math.degrees(TICK):.5f} deg).\n g = enter an offset in degrees; 0 = return to prior zero; ENTER = save this position as zero; q = abort/release.\nAll six joints stay powered. Support the arm before aborting or finishing.')
        if getattr(ask,'buffer','') and hasattr(keys,'pending'):
            keys.pending.extend(keys.tokens(ask.buffer));ask.buffer=''
        while True:
            key=keys.get(startup.monitor).lower()
            if key=='q':raise KeyboardInterrupt()
            try:
                if key in ('a','-','d','+','='):
                    sign=-1 if key in ('a','-') else 1;set_target(startup,servo_id,startup.zero_targets[servo_id]+joint['direction']*sign,anchor);status()
                elif key=='0':goto_offset(startup,servo_id,0.,anchor,getattr(keys,'poll_abort',lambda:None));status()
                elif key=='g':
                    text=keys.number(ask,startup.monitor).strip()
                    if text.lower()=='q':raise KeyboardInterrupt()
                    if text:
                        try:degrees=float(text)
                        except ValueError:raise AdjustmentRejected('Enter a signed number of degrees')
                        goto_offset(startup,servo_id,degrees,anchor,getattr(keys,'poll_abort',lambda:None));status()
                elif key in ('\r','\n'):
                    abort=getattr(keys,'poll_abort',lambda:None)
                    sample=capture_powered(startup,servo_id,abort)
                    try:candidate=corrected_profile(startup,servo_id,sample,anchor)
                    except ValueError as error:raise AdjustmentRejected(str(error))
                    abort();save(candidate);startup.profile=candidate
                    # Saving a measured reference must not change the powered
                    # goal that produced this physical pose under load.
                    startup.zero_verified=False;startup.monitor()
                    abort()
                    startup.log('fine_zero_saved',id=servo_id,zero_tick=sample['position']);output(f'Saved ID {servo_id} at encoder {sample["position"]}; all joints remain holding.');return
            except AdjustmentRejected as error:output('NOT APPLIED: '+str(error))


def run_session(startup,ask,save,key_factory=Keys,output=print):
    output('\nFINE TUNER — select a motor ID 1–6, then use left/right keys. Enter saves its new zero.\nCheck the wrist remains UNTWISTED. At this selection prompt, blank Enter verifies zeros and finishes.\nq aborts; finish/abort releases startup holds. Small encoder steps can be hidden by physical backlash or servo deadband.')
    output(' | '.join(f'{i}: {name}' for i,name in JOINTS.items()))
    while True:
        text=ask('Motor ID 1–6 (blank Enter = finish; q = abort):',startup.monitor).strip().lower()
        if not text:startup.verify_zero();return
        if text=='q':raise KeyboardInterrupt()
        if text not in {str(i) for i in JOINTS}:output('Choose 1–6, or press Enter without a number to finish.');continue
        tune(startup,int(text),ask,save,key_factory,output)


def main(argv=None):
    import argparse,json,os,signal,subprocess,sys
    from pathlib import Path
    from calibrate import ROOT,load_profile,save_profile
    from start_arm import GuidedStartup,TerminalPrompt,walkthrough,ros_command,validate_profile
    from servo_setup import SetupBus
    p=argparse.ArgumentParser(description='Fine tuner: shared physical zero/hold startup, then single-tick powered zero refinement. Existing calibration commands remain available.')
    p.add_argument('--hardware',action='store_true');p.add_argument('--calibration',type=Path,default=ROOT/'calibration/arm.json');p.add_argument('--port');p.add_argument('--domain',type=int,default=int(os.environ.get('ROS_DOMAIN_ID','42')));p.add_argument('--ros-distro',default=os.environ.get('ROS_DISTRO','jazzy'));p.add_argument('--plain',action='store_true');p.add_argument('--max-start-degrees',type=float,default=120.);args=p.parse_args(argv)
    if not args.hardware:p.error('Add --hardware only when ready for prompted physical zero/hold and powered tuning')
    if not sys.stdin.isatty() or not sys.stdout.isatty():p.error('Use an interactive terminal')
    if not 0<=args.domain<=232:p.error('Invalid ROS domain')
    if not math.isfinite(args.max_start_degrees) or not 0<args.max_start_degrees<=180:p.error('Startup capture window must be in (0,180] degrees')
    original=args.calibration.read_bytes();raw=json.loads(original);profile=load_profile(args.calibration,True,args.port or raw['port']);validate_profile(profile)
    if profile!=raw:raise RuntimeError('Calibration changed while loading; retry before enabling motors')
    expected=[original];backup=[None]
    def save(candidate):
        if args.calibration.read_bytes()!=expected[0]:raise RuntimeError('Calibration file changed outside this session; refusing to overwrite it')
        if backup[0] is None:
            from datetime import datetime,timezone
            path=args.calibration.with_name(args.calibration.name+'.fine-tuner-'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')+'.bak');path.write_bytes(original);backup[0]=path;print('Original session calibration backup:',path)
        save_profile(args.calibration,candidate);expected[0]=args.calibration.read_bytes()
    check=subprocess.run(ros_command(args,'ros2','run','pinchy_bringup','startup_ready.py','--assert-idle'),env=dict(os.environ,ROS_DOMAIN_ID=str(args.domain)),timeout=12)
    if check.returncode:raise RuntimeError('Stop the current arm-control launch before using the fine tuner; no motors enabled')
    bus=SetupBus(profile['port'],1_000_000,None);startup=GuidedStartup(bus,profile,args.max_start_degrees);prompt=TerminalPrompt()
    def interrupted(*unused):raise KeyboardInterrupt()
    for sig in (signal.SIGTERM,signal.SIGHUP):signal.signal(sig,interrupted)
    try:
        print('FINE TUNER: existing physical startup, followed by powered small-step zero refinement. No ROS handoff or EEPROM writes.')
        if not args.plain:
            from startup_dashboard import run_dashboard
            run_dashboard(startup,verify=False)
        elif not walkthrough(startup,prompt,verify=False):return 0
        run_session(startup,prompt,save)
        print('Session finished. Saved changes retained; support the arm while holds release. Restart normal startup before drawing and review stale rack/table references.')
    except (KeyboardInterrupt,EOFError):print('\nStopping fine tuner; previously saved changes are retained. Support the arm: releasing holds.')
    except Exception:
        if startup.touched:
            print('FAULT: no further tuning commands. Existing holds remain. Support the arm, then q or Ctrl+C to release.')
            try:
                while prompt('q = release and quit:',lambda:None)!='q':pass
            except (KeyboardInterrupt,EOFError):pass
        raise
    finally:
        for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):signal.signal(sig,signal.SIG_IGN)
        try:startup.release()
        finally:bus.close()
    return 0

if __name__=='__main__':
    try:raise SystemExit(main())
    except Exception as error:raise SystemExit(str(error))
