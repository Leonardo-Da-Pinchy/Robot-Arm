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
    def step_to(self,target):
        """Move all joints to `target` in nudge-sized pieces (at most 6 degrees per joint each, 5 deg/s)."""
        from action_msgs.msg import GoalStatus
        limits=model_limits(self.root())
        for name,value in zip(JOINTS,target):
            if not limits[name]['lower']<=value<=limits[name]['upper']:raise ValueError(f'{name} would leave its limits')
        while True:
            reason=self.blocked()
            if reason:raise ValueError('Not moved: '+reason)
            commanded,_=self.state();gap=np.subtract(target,commanded)
            if np.max(np.abs(gap))<1e-6:return
            piece=list(np.asarray(commanded)+gap*min(1.,MAX_STEP/np.max(np.abs(gap))))
            goal,seconds=jog_goal(commanded,piece,limits)
            accepted=self.client.send_goal_async(goal);self.wait(accepted,3.);self.handle=accepted.result()
            if not self.handle.accepted:self.handle=None;raise ValueError('Controller rejected the move')
            try:
                result=self.handle.get_result_async();self.wait(result,seconds+4.);outcome=result.result()
            finally:self.handle=None
            if outcome.status!=GoalStatus.STATUS_SUCCEEDED or outcome.result.error_code!=0:raise ValueError('Move did not finish cleanly: '+(outcome.result.error_string or f'status {outcome.status}'))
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


def teach_face(session,keys):
    """Touch the pen tip to the four physical corners of the mounted object's face."""
    from geometry_msgs.msg import PoseStamped
    from scipy.spatial.transform import Rotation
    from std_srvs.srv import Trigger
    from . import face_touch_off as touch
    from . import platform_setup as ps
    from .drawing_surfaces import PATCHES,default_setup_path,read_setup
    setup=read_setup(default_setup_path());name=setup['mounted']['object']
    faces=[p for p in setup['enabled_patches'] if PATCHES[p]['object']==name and PATCHES[p]['surface']['kind']=='plane']
    if not faces:raise ValueError(f'The {name} has no flat enabled face to touch off')
    patch=faces[0]
    if len(faces)>1:
        for i,f in enumerate(faces,1):print(f'  {i}  {f}')
        choice=keys.ask('  Which face? [1]: ') or '1'
        patch=faces[int(choice)-1] if choice.isdigit() and 1<=int(choice)<=len(faces) else faces[0]
    uv=touch.corner_uv(patch);modeled=touch.modeled_corners(setup,patch,uv);_,u_axis,v_axis,_=touch.face_frame(patch)
    rotation=touch.object_pose(setup)[:3,:3];u_axis,v_axis=rotation@u_axis,rotation@v_axis;normal=np.cross(u_axis,v_axis)
    camera=deque(maxlen=60)
    def on_pose(m):
        if m.header.frame_id!='base_link':return
        t=np.eye(4);q=m.pose.orientation;t[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();t[:3,3]=[m.pose.position.x,m.pose.position.y,m.pose.position.z]
        camera.append((time.monotonic(),t))
    subscription=session.node.create_subscription(PoseStamped,'/pinchy_perception/platform_pose_base',on_pose,10)
    touched={}
    width,height=np.ptp(uv[:,0]),np.ptp(uv[:,1])
    def nxt():return next((i for i in range(4) if i not in touched),None)
    def parts(d):return f'right {d@u_axis*1000:+.1f}, up the face {d@v_axis*1000:+.1f}, out of the face {d@normal*1000:+.1f} mm'
    def grab():
        i=nxt()
        if i is None:raise ValueError('All four corners are captured: w to fit and save, u to redo the last one')
        commanded=session.capture()['joint_radians']
        tip=forward_kinematics(session.root(),dict(zip(JOINTS,commanded)),'pointer_tip')[:3,3];touched[i]=tip
        print(f'  {touch.CORNER_NAMES[i].upper()} captured at (mm) '+', '.join(f'{v*1000:.1f}' for v in tip)+'.')
        print(f'  The model has that corner {np.linalg.norm(tip-modeled[i])*1000:.1f} mm away: pen is '+parts(tip-modeled[i])+' of it.')
        j=nxt();print('  Next: '+(touch.CORNER_NAMES[j].upper()+' corner.' if j is not None else 'all four done; press w to fit and save.'))
    def undo():
        if touched:i=max(touched);touched.pop(i);print(f'  {touch.CORNER_NAMES[i]} removed; capture it again.')
    def fit(show=True):
        if len(touched)<3:raise ValueError('Capture at least three corners first (all four is best)')
        idx=sorted(touched);centre,yaw,residuals,summary=touch.fit_platform(setup,modeled[idx],np.array([touched[i] for i in idx]))
        if show:
            print(f"  Fit: move the platform {np.linalg.norm(summary['shift_m'][:2])*1000:.1f} mm sideways "
                  f"(x {summary['shift_m'][0]*1000:+.1f}, y {summary['shift_m'][1]*1000:+.1f}), z {summary['shift_m'][2]*1000:+.1f} mm, turn {summary['turn_deg']:+.2f}°.")
            for i,r in zip(idx,residuals):print(f'    {touch.CORNER_NAMES[i]:>12}: before {np.linalg.norm(touched[i]-modeled[i])*1000:5.1f} mm, after the fit {r*1000:4.1f} mm')
            worst=max(residuals)
            if worst>.003:print(f'  WARNING: a corner is still {worst*1000:.1f} mm off after the fit: a corner was touched wrongly, the pen was tilted a lot, or the arm model bends the face. Redo that corner if unsure.')
        return centre,yaw,residuals,summary,idx
    def write():
        centre,yaw,residuals,summary,idx=fit()
        if keys.ask('  Save this placement and show it in the scene? [y/N]: ')!='y':print('  Not saved.');return False
        if session.blocked():raise ValueError('Keep the motion server idle and READY while saving')
        rms=math.sqrt(sum(r*r for r in residuals)/len(residuals))
        new=ps.updated_setup(setup,name,setup['mounted']['seating_yaw_deg'],centre,yaw,
            f"Pen touch-off of {patch} corners {time.strftime('%Y-%m-%d %H:%M:%S')} ({len(idx)} corners, rms {rms*1000:.1f} mm)")
        ps.save_setup(new)
        fresh=[t for at,t in camera if time.monotonic()-at<2.]
        try:camera_xyz,camera_yaw,_,_=ps.average_pose(fresh)
        except ValueError:camera_xyz=camera_yaw=None
        touch.write_reference(camera_xyz,camera_yaw,centre,yaw,dict(patch_id=patch,corners=[touch.CORNER_NAMES[i] for i in idx],residuals_m=residuals,**summary))
        print(f"\n  *** SAVED platform at x {centre[0]*1000:.1f}, y {centre[1]*1000:.1f}, z {centre[2]*1000:.1f} mm, yaw {yaw:.2f}° ***")
        if camera_xyz is None:print('  The camera did not see the platform, so camera placement cannot be corrected later: turn OFF "Follow the camera" in the draw window.')
        else:print('  Camera readings of this platform are now corrected by the same offset (Follow the camera and Capture current placement keep this calibration).')
        client=session.node.create_client(Trigger,'/pinchy_motion/apply_drawing_setup')
        if client.wait_for_service(timeout_sec=3.):
            done=threading.Event();future=client.call_async(Trigger.Request());future.add_done_callback(lambda _:done.set())
            if done.wait(20.) and future.result() is not None:print('  Scene: '+future.result().message)
            else:print('  Scene update did not answer; press Save and show in the draw window.')
        else:print('  Motion server not reachable; press Save and show in the draw window.')
        return True
    title=(f'FACE CORNERS of the {PATCHES[patch]["object_name"]} {PATCHES[patch]["face_name"].lower()} ({width:.0f} x {height:.0f} mm face; '
        f'{PATCHES[patch]["uv_description"]}).\n'
        '  Pen in the gripper, held as for drawing. For each corner: free-drive the tip near it, End free drive,\n'
        '  nudge joints until the tip JUST touches the very corner, keeping the pen roughly square to the face, then press c.\n'
        '  Order: '+', '.join(n.upper() for n in touch.CORNER_NAMES)+'.')
    try:
        jog_loop(session,keys,title,{'c':('capture the next corner here',grab),'u':('undo the last corner',undo),
            'f':('fit and show the error',lambda:fit() and False),'w':('fit, review, save and show',write)})
    finally:session.node.destroy_subscription(subscription)


GRID_LIFT_M=.02
GRID_HOVER_M=.015
GRID_STEPS_MM=(5.,2.,1.,.5,.2)
GRID_CONTACT_V=(.10,.6)   # sensor drop for a light touch: about 0.3-1.2 mm of pen press


def grid_sequence():
    """Snake through the 25 points, row 1 nearest the robot."""
    from . import workspace_calibration as wc
    order=[]
    for row in range(1,6):
        columns=range(1,6) if row%2 else range(5,0,-1)
        order+=[dict(point=wc.label(row,c),tilt_deg=0.,roll_deg=0.) for c in columns]
    return order


def pen_rotation(tilt_deg,roll_deg):
    from scipy.spatial.transform import Rotation
    return Rotation.from_euler('z',roll_deg,degrees=True).as_matrix()@Rotation.from_euler('y',tilt_deg,degrees=True).as_matrix()@np.diag([1.,-1.,-1.])


class Mover:
    """Lift straight up through the controller, then plan/execute through the motion server."""
    def __init__(self,session,hardware):
        from rclpy.action import ActionClient
        from pinchy_motion_interfaces.srv import PlanPose
        from pinchy_motion_interfaces.action import ExecutePlan
        self.session=session;self.hardware=hardware
        self.planner=session.node.create_client(PlanPose,'/pinchy_motion/plan_pose');self.executor=ActionClient(session.node,ExecutePlan,'/pinchy_motion/execute_plan')
    def lift(self,distance=GRID_LIFT_M):
        from .ik import BoundedIK
        root=self.session.root();commanded,_=self.session.state();solver=BoundedIK(root,model_limits(root))
        pose=solver.evaluate(np.asarray(commanded))[0];target=pose.copy();target[2,3]+=distance
        found=solver.search(target,np.asarray(commanded),'tool_axis',valid=lambda q:np.max(np.abs(np.asarray(q)-commanded))<.35,budget=2.)
        if found is None:raise ValueError('No small joint move lifts the pen straight up here; free-drive it up instead')
        self.session.step_to(list(found))
    def shift(self,offset_m):
        """Move the pen tip by a small base-frame x/y/z offset, keeping the pen's angle."""
        from .ik import BoundedIK
        root=self.session.root();commanded,_=self.session.state();solver=BoundedIK(root,model_limits(root))
        target=solver.evaluate(np.asarray(commanded))[0].copy();target[:3,3]+=offset_m
        found=solver.search(target,np.asarray(commanded),'full',valid=lambda q:np.max(np.abs(np.asarray(q)-commanded))<.2,budget=1.5)
        if found is None:raise ValueError('That step needs a big joint change here; try a smaller step')
        self.session.step_to(list(found))
    def go(self,point,table_z,tilt_deg=0.,roll_deg=0.):
        from geometry_msgs.msg import PoseStamped
        from scipy.spatial.transform import Rotation
        from pinchy_motion_interfaces.srv import PlanPose
        from pinchy_motion_interfaces.action import ExecutePlan
        from . import workspace_calibration as wc
        reason=self.session.blocked()
        if reason:raise ValueError('Not moved: '+reason)
        if not self.planner.service_is_ready() or not self.executor.server_is_ready():raise ValueError('Motion server planning/execution is not available')
        # Pen straight down where the arm can; otherwise (far rows) a few modest tilts, then any angle.
        leans=[(0.,0.),(15.,0.),(15.,180.),(30.,180.)]
        candidates=[('tool_axis',pen_rotation(*lean),lean) for lean in leans]+[('position',pen_rotation(0.,0.),None)]
        message=None
        for mode,R,lean in candidates:
            target=PoseStamped();target.header.frame_id='base_link'
            target.pose.position.x,target.pose.position.y,target.pose.position.z=(float(v) for v in (wc.grid_point(*wc.parse_label(point),table_z)-R[:,2]*GRID_HOVER_M))
            x,y,z,w=Rotation.from_matrix(R).as_quat();target.pose.orientation.x,target.pose.orientation.y,target.pose.orientation.z,target.pose.orientation.w=float(x),float(y),float(z),float(w)
            future=self.planner.call_async(PlanPose.Request(target=target,velocity_scaling=.25,acceleration_scaling=.25,orientation_mode=mode,path_mode=''))
            self.session.wait(future,60.);result=future.result()
            if result.success:break
            message=result.message
        else:raise ValueError('Could not plan the move above '+point+': '+str(message))
        sent=self.executor.send_goal_async(ExecutePlan.Goal(plan_id=result.plan_id,hardware_confirmed=self.hardware));self.session.wait(sent,5.)
        handle=sent.result()
        if not handle.accepted:raise ValueError('The robot refused the move')
        done=handle.get_result_async();self.session.wait(done,90.)
        if not done.result().result.success:raise ValueError('Move did not finish: '+done.result().result.message)
        return lean!=(0.,0.)


def teach_grid(session,keys,hardware):
    """Pen-tip touches on the 5 x 5 table grid; fit and save the joint zeros."""
    from . import workspace_calibration as wc
    path=wc.calibration_dir()/'workspace_touches_in_progress.json'
    touches=[]
    if path.exists():
        try:
            old=json.loads(path.read_text())
            if keys.ask(f"  Resume the {len(old['touches'])} touches saved {time.strftime('%b %d %H:%M',time.localtime(old['updated_unix']))}? [Y/n]: ")!='n':touches=old['touches']
        except (ValueError,KeyError):pass
    profile=json.loads((wc.calibration_dir()/'arm.json').read_text())
    try:table_z=float(json.loads((wc.calibration_dir()/'table_plane.json').read_text())['fit']['center_m'][2])
    except (OSError,ValueError,KeyError):table_z=-.0145
    sequence=grid_sequence();done=lambda item:any(t['point']==item['point'] and abs(t.get('tilt_deg',0.)-item['tilt_deg'])<1 and abs(t.get('roll_deg',0.)-item['roll_deg'])<1 for t in touches)
    state=dict(index=next((i for i,item in enumerate(sequence) if not done(item)),len(sequence)))
    automatic=keys.ask('  After each capture, lift 20 mm and move above the next point automatically? [Y/n]: ')!='n'
    mover=Mover(session,hardware);sensor=dict(free=None)
    def volts():
        with session.lock:data=dict(session.status.get('force_sensor') or {})
        v=data.get('filtered_voltage_v')
        return float(v) if data.get('valid') and isinstance(v,(int,float)) else None
    def drop():
        """Pen-sensor drop below the free-air reading (highest seen since the last capture)."""
        v=volts()
        if v is None:return None
        sensor['free']=v if sensor['free'] is None else max(sensor['free'],v)
        return sensor['free']-v
    def table_estimate():return float(np.mean([t['tip_m'][2] for t in touches])) if touches else table_z
    def current():return sequence[state['index']] if state['index']<len(sequence) else None
    def describe(item):
        if item is None:return 'all points and re-touches are done: press f to fit, w to save'
        rc=wc.parse_label(item['point']);xyz=wc.grid_point(*rc)
        lean=''
        return f"{item['point']} (row {rc[0]} of 5 from the robot, column {rc[1]} from the camera side; x {xyz[0]*1000:.0f}, y {xyz[1]*1000:+.0f} mm{lean})"
    def persist():
        tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(dict(updated_unix=time.time(),touches=touches),indent=1));tmp.replace(path)
    def move_next():
        item=current()
        if item is None or not automatic:return
        try:
            print('  Lifting 20 mm…');mover.lift()
            print(f"  Moving above {describe(item)}…")
            tilted=mover.go(item['point'],table_estimate());time.sleep(.3);sensor['free']=None;drop()
            print('  About 15 mm above it'+(' (pen tilted: this one cannot be reached straight down; that is fine)' if tilted else '')+'. Bring the tip onto the mark with i/k j/l e/d, then c.')
        except ValueError as error:print('  Automatic move stopped: '+str(error)+'\n  Free-drive to the point instead.')
    def grab():
        item=current()
        if item is None:raise ValueError('Everything is captured; press f or w')
        contact=drop()
        if contact is None:
            if keys.ask('  Pen sensor not reading; capture without the contact check? [y/N]: ')!='y':return
        elif contact<GRID_CONTACT_V[0]:raise ValueError(f'Not touching (sensor drop {contact:.2f} V). Press d until the drop is {GRID_CONTACT_V[0]}-{GRID_CONTACT_V[1]} V')
        elif contact>GRID_CONTACT_V[1]:raise ValueError(f'Pressing too hard (sensor drop {contact:.2f} V). Press e (0.2-0.5 mm steps) until it is {GRID_CONTACT_V[0]}-{GRID_CONTACT_V[1]} V')
        sample=session.capture();q=sample['joint_radians'];root=session.root()
        tip=forward_kinematics(root,dict(zip(JOINTS,q)),'pointer_tip')
        goal=wc.grid_point(*wc.parse_label(item['point']),table_estimate())
        touches.append(dict(point=item['point'],tilt_deg=item['tilt_deg'],roll_deg=item['roll_deg'],commanded_rad=list(q),measured_rad=sample['measured_joint_radians'],
            tip_m=tip[:3,3].tolist(),pen_axis=tip[:3,2].tolist(),captured_unix=sample['captured_unix'],sensor_drop_v=contact));persist();sensor['free']=None
        off=(tip[:3,3]-goal)*1000
        print(f"  {item['point']} captured ({len(touches)} touches). Model says the tip is x {off[0]:+.1f}, y {off[1]:+.1f} mm from the mark; height {tip[2,3]*1000:.1f} mm.")
        state['index']+=1
        while current() is not None and done(current()):state['index']+=1
        print('  Next: '+describe(current()));move_next()
    def undo():
        if touches:gone=touches.pop();persist();print(f"  Removed the last touch ({gone['point']}).");state['index']=next((i for i,item in enumerate(sequence) if not done(item)),len(sequence));print('  Next: '+describe(current()))
    def skip():
        state['index']=min(state['index']+1,len(sequence));print('  Skipped. Next: '+describe(current()));move_next()
    def goto():
        text=keys.ask('  Go to which point (e.g. 23 or R2C3)? ')
        rc=wc.parse_label(text);item=dict(point=wc.label(*rc),tilt_deg=0.,roll_deg=0.)
        match=next((i for i,s in enumerate(sequence) if s['point']==item['point'] and not done(s)),None)
        if match is not None:state['index']=match
        else:sequence.insert(state['index'],item)
        print('  Next: '+describe(current()));move_next()
    def report():
        print('  Fitting (about half a minute)…');r=wc.evaluate(session.root(),touches,profile,table_estimate())
        print(f"  Before: {r['before_rms_m']*1000:.2f} mm RMS, worst {r['before_max_m']*1000:.1f} mm.  After: {r['rms_m']*1000:.2f} mm RMS, worst {r['max_m']*1000:.1f} mm.")
        for name in JOINTS:print(f"    {name:>13}: zero correction {r['correction_deg'][name]:+.2f}°  (± {r['std_deg'][name]:.2f}°)  -> zero tick {profile['joints'][name]['zero_tick']} to {r['zero_ticks'][name]}")
        print(f"    pen length vs model {r['pen_length_m']*1000:+.1f} mm (not saved; changes with each grip), table height {r['table_z_m']*1000:.1f} mm")
        if r['leave_one_out_m']:worst=max(r['leave_one_out_m'],key=r['leave_one_out_m'].get);print(f"    leave-one-point-out: worst {worst} predicted {r['leave_one_out_m'][worst]*1000:.1f} mm off")
        bad=sorted(r['per_touch'],key=lambda t:-t['after_m'])[:3];print('    largest after the fit: '+', '.join(f"{t['point']} {t['after_m']*1000:.1f} mm" for t in bad))
        print('  READY TO SAVE.' if r['ok'] else '  NOT SAVEABLE YET:\n    - '+'\n    - '.join(r['problems']))
        return r
    def write():
        r=report()
        if not r['ok']:return False
        if keys.ask('  Write these zeros to calibration/arm.json (backups kept) and convert the rack and table points? [y/N]: ')!='y':print('  Not saved.');return False
        if session.blocked():raise ValueError('Keep the motion server idle and READY while saving')
        with session.lock:model=session.model
        summary=wc.apply(model,r,touches)
        print('\n  *** SAVED new joint zeros ***');print('  '+', '.join(f"{n} {summary['old_zero_ticks'][n]}->{summary['new_zero_ticks'][n]}" for n in JOINTS))
        print('  Backups:',', '.join(summary['backups'].values()));print('  Raw touches:',summary['touches'])
        for holder,note in summary['rack'].items():print(f'  {holder}: {note}')
        print('  Table plane:',summary['table'])
        print('  RESTART the arm stack to use them. Then redo the face-corner touch-off (f) and check a pen pickup.')
        path.unlink(missing_ok=True);return True
    print(f"\nWORKSPACE GRID: 25 points 0.1 m apart; row 1 is {wc.GRID_FIRST_ROW_X_M*1000:.1f} mm in front of the base (5 in from the motor-holder back face),")
    print('  column 3 on the robot centreline. The arm goes about 15 mm above each point; you bring the tip down onto the mark.')
    print('  Pen gripped firmly. Put the pen TIP on the exact grid mark (cross centre), just touching, then press c.')
    print(f'  {len(touches)} touches so far. Next: '+describe(current()))
    if automatic and current() is not None:move_next()
    size=dict(index=2)
    def mover_key(axis,sign):
        def run():
            mm=GRID_STEPS_MM[size['index']];offset=np.zeros(3);offset[axis]=sign*mm/1000;mover.shift(offset);time.sleep(.3);d=drop()
            state='' if d is None else f"   sensor drop {d:.2f} V "+('(touching - ready for c)' if GRID_CONTACT_V[0]<=d<=GRID_CONTACT_V[1] else '(too hard - press e)' if d>GRID_CONTACT_V[1] else '(not touching)')
            print(f"  {'xyz'[axis]} {sign*mm:+g} mm"+state)
        return run
    def step_size():size['index']=(size['index']+1)%len(GRID_STEPS_MM);print(f"  step {GRID_STEPS_MM[size['index']]:g} mm")
    jog_loop(session,keys,'GRID touches (pen tip on each mark).',{
        'i':('tip away from the robot (+x)',mover_key(0,1)),'k':('tip toward the robot (-x)',mover_key(0,-1)),
        'l':('tip toward column 5 (+y)',mover_key(1,1)),'j':('tip toward column 1 (-y)',mover_key(1,-1)),
        'e':('tip up',mover_key(2,1)),'d':('tip down',mover_key(2,-1)),'s':('change the x/y/z step: 5, 2, 1, 0.5, 0.2 mm (starts at 1)',step_size),
        'c':('capture this point, then move to the next',grab),'u':('undo the last touch',undo),
        'n':('skip this point',skip),'g':('go to a chosen point',goto),'f':('fit and show the result (nothing saved)',lambda:report() and False),'w':('fit, check and save the zeros',write)})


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
                print('  t          table contacts\n  f          drawing face corners (pen touch-off of the platform object)\n  z          workspace grid: calibrate the joint zeros (25 table points)\n  q          quit')
                key=''
                while not key:key=keys.read()
                if key=='q':return
                if key in '123':teach_holder(session,keys,int(key),path)
                elif key=='t':teach_table(session,keys,hardware)
                elif key=='z':
                    try:teach_grid(session,keys,hardware)
                    except (ValueError,KeyError,OSError) as error:print('  '+str(error))
                elif key=='f':
                    try:teach_face(session,keys)
                    except (ValueError,KeyError,OSError) as error:print('  '+str(error))
    except (EOFError,KeyboardInterrupt):session.cancel();print('\nStopped; anything already saved is kept.')
    except (ValueError,KeyError) as error:p.exit(1,str(error)+'\n')
    finally:
        if rclpy.ok():rclpy.shutdown()
        thread.join(timeout=2);node.destroy_node()


if __name__=='__main__':main()
