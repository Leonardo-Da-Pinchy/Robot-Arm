"""Terminal fine-jog teaching for rack marker points and table contacts.

Free-drive near the point, end free drive, then nudge one joint at a time
through the running arm_controller until the hand is exactly on the point.
The COMMANDED joint angles are saved, not the measured ones: the servos settle
up to about a degree away from their command under load, so replaying a
hand-moved (measured) capture lands somewhere else. Replaying a command lands
where that command landed.

This is not a second servo writer. Every nudge is one small trajectory goal to
the same controller the planner uses, at most 6 degrees and 5 deg/s, and only
while the motion server reports READY and idle. Like the commissioning joint
sliders, nudges are checked against joint limits only, NOT against collisions:
watch the arm.
"""
import argparse,copy,json,math,select,sys,termios,threading,time,tty
import xml.etree.ElementTree as ET
from collections import deque
import numpy as np

from pinchy_bringup.control_contract import JOINTS,CONTROLLER_STATE,TRAJECTORY_ACTION,model_limits,motion_duration
from . import rack_teaching as saved
from . import table_plane as table
from .geometry import forward_kinematics

STEPS_DEG=(.1,.25,.5,1.,2.)
BIG=3  # [ and ] nudge three times the selected step
MAX_STEP=math.radians(STEPS_DEG[-1]*BIG)
JOG_SPEED=math.radians(5.)
JOG_ACCELERATION=math.radians(30.)
HOVER_ABOVE_TIP=.003
MAX_DESCENT=.099
BORE_DATUM=np.array([0.,-.087,.0188,1.])  # bare gripper bore in pen_holder_link, as rack_teaching uses
TABLE_CONTACT=dict(frame='pen_holder_link',xyz_m=[0.,-.087,.0188],normal=[0.,-1.,0.],verified=False,
    source='CAD front-face candidate; operator verified',spring_state='operator-confirmed repeatable contact')


def jog_target(commanded,index,step,limits):
    """Commanded joints after one nudge; refuses large steps and limit crossings."""
    if len(commanded)!=len(JOINTS) or not all(math.isfinite(v) for v in commanded):raise ValueError('No complete commanded position yet')
    if not 0<=index<len(JOINTS):raise ValueError('Unknown joint')
    if not math.isfinite(step) or step==0 or abs(step)>MAX_STEP+1e-12:raise ValueError('Nudges are limited to 6 degrees')
    target=list(commanded);target[index]+=step;limit=limits[JOINTS[index]]
    if not limit['lower']<=target[index]<=limit['upper']:
        raise ValueError(f"{JOINTS[index]} would leave its limits ({math.degrees(limit['lower']):.1f}..{math.degrees(limit['upper']):.1f} deg)")
    return target


def jog_goal(commanded,target,limits):
    """Two-point rest-to-rest goal from the current command, as the joint sliders send."""
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    distances=[abs(b-a) for a,b in zip(commanded,target)]
    if max(distances)>MAX_STEP+1e-12:raise ValueError('Nudges are limited to 6 degrees')
    velocities=[min(JOG_SPEED,limits[n]['velocity']) for n in JOINTS]
    seconds=motion_duration(distances,velocities,min([JOG_ACCELERATION]+[limits[n]['acceleration'] for n in JOINTS]))
    goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=list(JOINTS)
    start=JointTrajectoryPoint(positions=list(commanded),velocities=[0.]*6,accelerations=[0.]*6)
    end=JointTrajectoryPoint(positions=list(target),velocities=[0.]*6,accelerations=[0.]*6)
    ns=round(seconds*1e9);end.time_from_start.sec,end.time_from_start.nanosec=divmod(ns,1_000_000_000)
    goal.trajectory.points=[start,end]
    return goal,seconds


def commanded_sample(commanded,measured_rows,now,status=None):
    """Snapshot in the rack_teaching format, holding the commanded joints."""
    rows=[r for r in measured_rows if now-r[0]<=1.]
    if len(rows)<5 or now-rows[-1][0]>.3 or rows[-1][0]-rows[0][0]<.6:raise ValueError('Need about one second of fresh joint feedback; wait and try again')
    q=np.array([r[1] for r in rows]);spread=np.ptp(q,axis=0)
    if spread.max()>math.radians(.2):raise ValueError('Arm is still moving; wait for it to settle')
    measured=q.mean(0)
    sample=dict(joint_radians=[float(v) for v in commanded],measured_joint_radians=measured.tolist(),
        command_minus_measured_deg=np.degrees(np.asarray(commanded)-measured).tolist(),joint_spread_deg=np.degrees(spread).tolist(),
        samples=len(rows),captured_unix=time.time(),capture='powered_fine_jog_commanded')
    if status:
        sample['motion_safety']=status.get('safety','')
        pressure=copy.deepcopy(status.get('force_sensor',{}))
        sample['pressure']=pressure if pressure.get('valid') and (pressure.get('age_s') or 0)<=.15 else None
    return sample


def bore(root,sample):
    """Modeled bare gripper-bore point and holder pose for a capture."""
    saved.sample_pose(root,sample)  # finite values inside live limits
    mount=forward_kinematics(root,dict(zip(JOINTS,sample['joint_radians'])),'pen_holder_link')
    return (mount@BORE_DATUM)[:3]


def line_record(root,existing,tip,hole,above=HOVER_ABOVE_TIP):
    """Rack record from two captures: bore at the pen tip, and bore lined up with the empty hole.

    The two bore points define the pen line. The hover is the tip capture moved
    `above` along that line, away from the hole, with its orientation unchanged.
    Pickup then descends straight down (world Z) from the hover to the hole
    height; `sideways_at_hole_m` reports how far that vertical path ends from
    the captured hole point.
    """
    from .ik import BoundedIK
    upper,lower=bore(root,tip),bore(root,hole);line=upper-lower;length=float(np.linalg.norm(line))
    if not .01<=length<=.20:raise ValueError(f'Pen tip and hole points are {length*1000:.1f} mm apart; expected 10..200 mm')
    direction=line/length
    if direction[2]<math.cos(math.radians(20)):raise ValueError('Pen line is more than 20 degrees from vertical, or the two points are swapped')
    hover_bore=upper+above*direction;hole_depth=float(hover_bore[2]-lower[2])
    # The pickup planner accepts at most 100 mm of insertion; a deeper hole point still defines the line.
    span=min(hole_depth,MAX_DESCENT);floor=None
    # A previous record for this model already holds a lowest insertion height the
    # planner accepted; never descend below it just because the hole point is lower.
    if existing is not None and existing.get('model_signature')==saved.signature(root) and 'bottom' in existing.get('snapshots',{}):
        floor=float(saved.sample_pose(root,existing['snapshots']['bottom'])[2,3])
        span=min(span,float(saved.sample_pose(root,tip)[2,3]+above*direction[2]-floor))
        if span<.001:raise ValueError('Hover would be below the previously saved lowest insertion height')
    solver=BoundedIK(root,model_limits(root));seed=list(tip['joint_radians']);base=saved.sample_pose(root,tip)
    def derived(shift,label):
        nonlocal seed
        target=base.copy();target[:3,3]+=shift
        q=solver.search(target,seed,'full',valid=lambda c:float(np.max(np.abs(np.asarray(c)-tip['joint_radians'])))<1.2,budget=2.,attempts=8,position_tolerance=1e-6,angle_tolerance=1e-5)
        if q is None:raise ValueError(f'Cannot reach the {label} point from the captured tip joints inside the joint limits')
        seed=list(q);return dict(joint_radians=[float(v) for v in q],derived=label,captured_unix=time.time(),capture='fine_teach_line')
    down=np.array([0.,0.,-1.])
    snapshots=dict(top=derived(above*direction,'hover'),middle=derived(above*direction+down*span/2,'halfway down'),bottom=derived(above*direction+down*span,'lowest descent'))
    sideways=float(np.linalg.norm(hover_bore[:2]-lower[:2]))
    record=copy.deepcopy(existing) if existing is not None and existing.get('model_signature')==saved.signature(root) else {}
    for stale in ('alignment_samples','alignment_review','review','warnings_accepted','warnings_accepted_unix','world_xy_offset_source','fine_teach_points'):record.pop(stale,None)
    record.update(active=False,model_signature=saved.signature(root),joint_order=list(JOINTS),snapshots=snapshots,hardware_qualified=False,
        source='powered_fine_jog_two_point_line',planning_mode='top_vertical',world_xy_offset_m=[0.,0.],approach_above_m=0.,
        fine_teach=dict(pen_tip=copy.deepcopy(tip),hole=copy.deepcopy(hole),hover_above_tip_m=above,line_length_m=length,
            line_tilt_deg=float(math.degrees(math.acos(min(1.,direction[2])))),hole_below_hover_m=hole_depth,descent_capped=bool(span<hole_depth-1e-9),kept_lowest_pointer_z_m=floor,sideways_at_hole_m=sideways,bore_tip_m=upper.tolist(),bore_hole_m=lower.tolist()))
    record['vertical_span_m']=saved.vertical_span(root,record)
    record['review']=saved.review(root,record)
    return record


def table_sample(root,commanded,contact,stamp_ns):
    q=dict(zip(JOINTS,[float(v) for v in commanded]));transform=forward_kinematics(root,q,tip=contact['frame'])
    point=transform[:3,3]+transform[:3,:3]@np.array(contact['xyz_m']);normal=transform[:3,:3]@np.array(contact['normal'])
    return dict(xyz_m=point.tolist(),normal_into_table=normal.tolist(),joint_positions_rad=q,timestamp_ns=int(stamp_ns),capture='powered_fine_jog_commanded')


class Session:
    """ROS side: live model/feedback, readiness gate, one nudge at a time."""
    def __init__(self,node):
        from rclpy.action import ActionClient
        from rclpy.qos import QoSProfile,DurabilityPolicy
        from control_msgs.action import FollowJointTrajectory
        from control_msgs.msg import JointTrajectoryControllerState
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        self.node=node;self.lock=threading.Lock();self.history=deque(maxlen=500);self.model=None;self.status={};self.status_at=0.
        self.commanded=None;self.commanded_at=0.;self.handle=None
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String,'/robot_description',self.on_model,qos)
        node.create_subscription(JointState,'/joint_states',self.on_joints,20)
        node.create_subscription(JointTrajectoryControllerState,CONTROLLER_STATE,self.on_controller,20)
        node.create_subscription(String,'/pinchy_motion/status',self.on_status,qos)
        self.client=ActionClient(node,FollowJointTrajectory,TRAJECTORY_ACTION)
    def on_model(self,msg):
        with self.lock:self.model=msg.data
    def on_status(self,msg):
        try:data=json.loads(msg.data)
        except ValueError:return
        with self.lock:self.status=data;self.status_at=time.monotonic()
    def on_joints(self,msg):
        data=dict(zip(msg.name,msg.position))
        if len(msg.name)==len(msg.position) and all(n in data and math.isfinite(data[n]) for n in JOINTS):
            with self.lock:self.history.append((time.monotonic(),[data[n] for n in JOINTS]))
    def on_controller(self,msg):
        positions=msg.output.positions if len(msg.output.positions)==len(msg.joint_names) else msg.reference.positions
        data=dict(zip(msg.joint_names,positions))
        if all(n in data and math.isfinite(data[n]) for n in JOINTS):
            with self.lock:self.commanded=[data[n] for n in JOINTS];self.commanded_at=time.monotonic()
    def root(self):
        with self.lock:
            if not self.model:raise ValueError('No robot_description on this domain; start the normal motion application first')
            return ET.fromstring(self.model)
    def blocked(self):
        """Reason nudging/capturing is not allowed right now, or ''."""
        now=time.monotonic()
        with self.lock:
            if not self.model:return 'waiting for robot model'
            if now-self.status_at>1.:return 'motion server status is stale; keep the normal application running'
            status=self.status
            if status.get('active') or (status.get('job') or {}).get('state')=='executing':return 'motion server is executing'
            if status.get('free_drive_phase','idle')!='idle' or str(status.get('safety','')).startswith('FREE_DRIVE'):return 'free drive is on: press End free drive first'
            if status.get('safety')!='READY':return 'motion status is '+str(status.get('safety'))
            if self.commanded is None or now-self.commanded_at>.5:return 'no fresh controller command feedback'
            if not self.history or now-self.history[-1][0]>.5:return 'no fresh joint feedback'
        if not self.client.server_is_ready():return 'arm controller action is not ready'
        return ''
    def state(self):
        with self.lock:return (list(self.commanded) if self.commanded else None,list(self.history[-1][1]) if self.history else None)
    def nudge(self,index,step):
        from action_msgs.msg import GoalStatus
        reason=self.blocked()
        if reason:raise ValueError('Not moved: '+reason)
        limits=model_limits(self.root());commanded,_=self.state()
        goal,seconds=jog_goal(commanded,jog_target(commanded,index,step,limits),limits)
        accepted=self.client.send_goal_async(goal);self.wait(accepted,3.)
        self.handle=accepted.result()
        if not self.handle.accepted:self.handle=None;raise ValueError('Controller rejected the nudge')
        try:
            result=self.handle.get_result_async();self.wait(result,seconds+4.)
            outcome=result.result()
        finally:self.handle=None
        if outcome.status!=GoalStatus.STATUS_SUCCEEDED or outcome.result.error_code!=0:
            raise ValueError('Nudge did not finish cleanly: '+(outcome.result.error_string or f'status {outcome.status}'))
        time.sleep(.25)
    def wait(self,future,seconds):
        deadline=time.monotonic()+seconds
        while not future.done():
            if time.monotonic()>deadline:
                self.cancel();raise ValueError('Controller did not answer in time; nudge cancelled')
            time.sleep(.01)
    def cancel(self):
        if self.handle is not None:
            try:self.handle.cancel_goal_async()
            except Exception:pass
    def capture(self):
        reason=self.blocked()
        if reason:raise ValueError('Not captured: '+reason)
        with self.lock:commanded=list(self.commanded);rows=list(self.history);status=copy.deepcopy(self.status)
        return commanded_sample(commanded,rows,time.monotonic(),status)


class Keys:
    """Single-key terminal input; restores the terminal on exit."""
    def __enter__(self):
        self.fd=sys.stdin.fileno();self.old=termios.tcgetattr(self.fd);tty.setcbreak(self.fd);return self
    def __exit__(self,*args):termios.tcsetattr(self.fd,termios.TCSADRAIN,self.old)
    def read(self,timeout=.5):
        ready,_,_=select.select([sys.stdin],[],[],timeout)
        return sys.stdin.read(1) if ready else ''
    def ask(self,prompt):
        termios.tcsetattr(self.fd,termios.TCSADRAIN,self.old)
        try:return input(prompt).strip().lower()
        finally:tty.setcbreak(self.fd)


def show(session,joint,step_deg):
    commanded,measured=session.state()
    if commanded is None or measured is None:print('  (waiting for feedback)');return
    try:
        pose=forward_kinematics(session.root(),dict(zip(JOINTS,commanded)),'pointer_tip')
        tip='  pointer tip of command (mm): '+', '.join(f'{v*1000:.2f}' for v in pose[:3,3])
    except Exception as error:tip='  model pose unavailable: '+str(error)
    print('  joint       '+'  '.join(f'{i+1}:{n[:10]:>10}' for i,n in enumerate(JOINTS)))
    print('  commanded   '+'  '.join(f'{math.degrees(v):12.2f}' for v in commanded))
    print('  measured    '+'  '.join(f'{math.degrees(v):12.2f}' for v in measured))
    print(tip)
    reason=session.blocked()
    print(f'  selected joint {joint+1} ({JOINTS[joint]}), step {step_deg:g} deg ([ ] move {step_deg*BIG:g})'+(' | BLOCKED: '+reason if reason else ' | ready'))


def jog_loop(session,keys,title,actions):
    """Shared key loop. `actions` maps a key to (description, callback); a callback returning True leaves."""
    joint=0;step=1
    def menu():
        print('\n'+title)
        print('  1-6 select joint | + / - nudge one step | ] / [ nudge 3 steps | . / , bigger/smaller step | p show position | q back')
        for key,(text,_) in actions.items():print(f'  {key} {text}')
        show(session,joint,STEPS_DEG[step])
    menu()
    while True:
        key=keys.read()
        if not key:continue
        if key=='q':return
        if key in '123456':joint=int(key)-1;print(f'  joint {joint+1} ({JOINTS[joint]})')
        elif key in '.>':step=min(step+1,len(STEPS_DEG)-1);print(f'  step {STEPS_DEG[step]:g} deg ([ ] move {STEPS_DEG[step]*BIG:g})')
        elif key in ',<':step=max(step-1,0);print(f'  step {STEPS_DEG[step]:g} deg ([ ] move {STEPS_DEG[step]*BIG:g})')
        elif key in '+=-_[]':
            amount=(1 if key in '+=]' else -1)*STEPS_DEG[step]*(BIG if key in '[]' else 1)
            try:
                session.nudge(joint,math.radians(amount));commanded,measured=session.state()
                print(f'  {JOINTS[joint]} {amount:+g} deg -> commanded {math.degrees(commanded[joint]):.2f}, measured {math.degrees(measured[joint]):.2f}')
            except ValueError as error:print('  '+str(error))
        elif key in ('p','?'):menu()
        elif key in actions:
            try:
                if actions[key][1]():return
            except (ValueError,KeyError) as error:print('  '+str(error))


def saved_line(record,root=None):
    if not record:return 'nothing saved yet'
    top=record.get('snapshots',{}).get('top',{});when=time.strftime('%b %d %H:%M:%S',time.localtime(top.get('captured_unix',0)))
    kind='fine_teach (commanded)' if str(top.get('capture','')).startswith(('powered_fine_jog','fine_teach')) else 'hand-moved (measured)'
    return f"hover saved {when} by {kind}, waits {record.get('approach_above_m',0.)*1000:.0f} mm above it, {'in use' if record.get('active') else 'NOT in use'}"


def teach_holder(session,keys,number,path):
    holder='pen_hole_'+str(number);captures={}
    existing=copy.deepcopy(saved.read(path)['holders'].get(holder))
    def grab(point,label):
        def run():
            captures[point]=session.capture();s=captures[point]
            print(f'  Captured {label} at commanded joints (deg): '+', '.join(f'{math.degrees(v):.2f}' for v in s['joint_radians']))
            missing=[name for key,name in (('tip','PEN TIP (t)'),('hole','HOLE (h)')) if key not in captures]
            print('  Not saved yet: '+('still need '+' and '.join(missing) if missing else 'press w to review and save.'))
        return run
    def write():
        if 'tip' not in captures or 'hole' not in captures:raise ValueError('Capture both the PEN TIP (t) and the HOLE (h) first')
        root=session.root();record=line_record(root,existing,captures['tip'],captures['hole']);report=record['review'];line=record['fine_teach']
        new=saved.sample_pose(root,record['snapshots']['top'])[:3,3]
        print(f"  Pen line: {line['line_length_m']*1000:.1f} mm long, {line['line_tilt_deg']:.1f} deg from vertical.")
        print(f"  Hover: {line['hover_above_tip_m']*1000:.0f} mm above the pen tip on that line; hole point is {line['hole_below_hover_m']*1000:.1f} mm below it.")
        print(f"  Lowest descent: {record['vertical_span_m']*1000:.1f} mm straight down"+(' (stops at the previously saved lowest height or the planner limit; the sensor still stops it on contact).' if line['descent_capped'] else ' (the hole height).'))
        print(f"  Straight-down descent ends {line['sideways_at_hole_m']*1000:.1f} mm sideways from your hole point.")
        if line['sideways_at_hole_m']>.002:print('  WARNING: more than 2 mm sideways. The two points are not above each other; re-nudge one of them unless the pen really leans.')
        try:
            old=saved.taught_seat(root,holder) if existing and existing.get('active') and existing.get('model_signature')==record['model_signature'] else None
            if old is not None:
                old=old[:3,3]+[0.,0.,existing['vertical_span_m']+existing.get('approach_above_m',0.)];d=(new-old)*1000
                print(f'  Change from the hover used until now (mm): X {d[0]:+.2f}, Y {d[1]:+.2f}, Z {d[2]:+.2f}')
        except (ValueError,KeyError):pass
        for issue in report['warnings']:print('  WARNING:',issue)
        if not report['record_usable']:raise ValueError('Derived points are not usable; recapture the pen tip and hole')
        if keys.ask('  Save and use this for pickup planning? [y/N]: ')!='y':print('  NOT SAVED.');return False
        if session.blocked():raise ValueError('Keep the motion server idle and READY while saving')
        record['active']=True;record['warnings_accepted']=bool(report['warnings'])
        if record['warnings_accepted']:record['warnings_accepted_unix']=time.time()
        saved.save_holder(holder,record,path)
        check=saved.read(path)['holders'][holder]
        if check['snapshots']['top']['joint_radians']!=record['snapshots']['top']['joint_radians']:raise ValueError('Save could not be confirmed; file does not hold the new point')
        print(f'\n  *** SAVED holder {number} at '+time.strftime('%H:%M:%S')+' ***')
        print('  File:',path,'(previous version backed up)')
        print('  Now:',saved_line(check))
        print('  An open pickup setup window reloads it within a second and resets its routine.');return True
    title=(f'HOLDER {number}. Currently: {saved_line(existing)}.\n'
        'Two points, in either order, with the EMPTY open gripper:\n'
        '  PEN TIP: pen standing in the rack, gripper bore centered on the top end of the pen.\n'
        '  HOLE:    pen taken out, gripper bore lined up with the empty rack hole.\n'
        f'The line through them is the pen line. Pickup will hover {HOVER_ABOVE_TIP*1000:.0f} mm above the pen tip on that line, then go straight down.')
    jog_loop(session,keys,title,{'t':('capture PEN TIP here',grab('tip','PEN TIP')),'h':('capture HOLE here',grab('hole','HOLE')),'w':('review and save this holder',write)})


def teach_table(session,keys,hardware):
    path=table.default_path(hardware);previous=json.loads(path.read_text()) if path.exists() else {}
    contact=copy.deepcopy(previous.get('contact',TABLE_CONTACT));tolerance=previous.get('fit_tolerance_m',.006)
    mode=previous.get('fit_mode','base_parallel');role=previous.get('scene_role','workspace_floor');samples=[]
    print(f"\nTABLE. Contact datum: {contact['frame']} offset (mm) {[round(v*1000,2) for v in contact['xyz_m']]}, {mode} fit, tolerance {tolerance*1000:g} mm.")
    if keys.ask('  Pen removed and the flat holder face is the part touching the table? [y/N]: ')!='y':print('  Cancelled.');return
    contact['verified']=True
    def fit():
        document=table.profile(session.model,contact,samples,tolerance,mode,role);f=document['fit']
        print(f"  Fit: table Z {f['center_m'][2]*1000:.2f} mm | RMS {f['rms_m']*1000:.2f} mm | worst {f['max_error_m']*1000:.2f} mm | {len(samples)} contacts")
        return document
    def grab():
        commanded=session.capture()['joint_radians']
        samples.append(table_sample(session.root(),commanded,contact,session.node.get_clock().now().nanoseconds))
        print(f"  Contact {len(samples)} at (mm) "+', '.join(f'{v*1000:.2f}' for v in samples[-1]['xyz_m'])+'. Free-drive to the next spot, end free drive, nudge, capture.')
    def undo():
        if samples:samples.pop()
        print(f'  {len(samples)} contacts kept')
    def write():
        document=fit()
        if keys.ask('  Save this table? [y/N]: ')!='y':print('  Not saved.');return False
        if session.blocked():raise ValueError('Keep the motion server idle and READY while saving')
        table.validate(document,session.model);table.save(path,document)
        print('  Saved',path,'(previous kept as .bak). Retract clear, then press Activate in the table window (or restart motion) to use it.');return True
    jog_loop(session,keys,'TABLE contacts: capture 6-10 spread across the table in both directions (3 minimum).',
        {'c':('capture a contact here',grab),'u':('undo the last contact',undo),'f':('fit and show the error',lambda:fit() and False),'w':('fit, review and save',write)})


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--file',default=None,help='rack teaching file (default: the one pickup planning reads)');args=p.parse_args(argv)
    path=saved.PATH if args.file is None else __import__('pathlib').Path(args.file)
    import rclpy
    from rclpy.executors import ExternalShutdownException
    rclpy.init();node=rclpy.create_node('fine_teach');session=Session(node)
    def spin():
        try:rclpy.spin(node)
        except ExternalShutdownException:pass
    thread=threading.Thread(target=spin,daemon=True);thread.start()
    try:
        end=time.monotonic()+8
        while (session.model is None or not session.status) and time.monotonic()<end:time.sleep(.05)
        root=session.root();plugin=root.find('./ros2_control/hardware/plugin')
        hardware=plugin is not None and plugin.text=='pinchy_hardware/FeetechSystem'
        print(__doc__)
        print('REAL ARM.' if hardware else 'Mock arm.','Nudges move one joint by at most 6 degrees with NO collision check.')
        with Keys() as keys:
            if hardware and keys.ask('Type y to allow this terminal to nudge the real arm: ')!='y':return
            while True:
                print('\nWhat are you calibrating?')
                holders=saved.read(path)['holders']
                for i in (1,2,3):print(f"  {i}          hover point over holder {i}  [{saved_line(holders.get('pen_hole_'+str(i)))}]")
                print('  t          table contacts\n  q          quit')
                key=''
                while not key:key=keys.read()
                if key=='q':return
                if key in '123':teach_holder(session,keys,int(key),path)
                elif key=='t':teach_table(session,keys,hardware)
    except (EOFError,KeyboardInterrupt):session.cancel();print('\nStopped; anything already saved is kept.')
    except (ValueError,KeyError) as error:p.exit(1,str(error)+'\n')
    finally:
        if rclpy.ok():rclpy.shutdown()
        thread.join(timeout=2);node.destroy_node()


if __name__=='__main__':main()
