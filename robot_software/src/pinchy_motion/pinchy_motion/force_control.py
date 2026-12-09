"""Checked tabletop correction corridor and one combined-controller dispatch.

The controller follows one timed stroke; it does not receive a goal per sample.
Only bounded nib contacts with the selected calibrated table are permitted.
"""
import copy,json,math,threading,time,uuid
from pathlib import Path
import numpy as np
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from pinchy_motion_interfaces.srv import ConfigureForce
from pinchy_motion_interfaces.action import ExecutePlan
from pinchy_bringup.control_contract import JOINTS
from .envelope_grid import build_grid
from .geometry import seconds,set_seconds,segment_coefficients,evaluate,prepare_trajectory
from .tool_payload import PAYLOAD_ID


def fresh_sensor(server):
    # Planning/serialization may occupy Python callbacks. Wait for a new,
    # genuinely fresh conversion before arming; never extend its valid age.
    deadline=time.monotonic()+2.
    while True:
        try:return server.force_snapshot(required=True)
        except RuntimeError:
            if time.monotonic()>=deadline or server.stop_requested or server.model_changed:raise
            time.sleep(.02)


# First-touch reference (owner request, December 8): every stroke measures the
# sensor with the pen stationary in the air, then judges touch, hold pressure
# and overload as voltage drops from that reading. A load already trapped in
# the grip therefore no longer passes for paper contact.
# Values from the December 8-9 runs on the arm. Unloaded pen: 0.005 V in-air
# noise, contact drops of 0.30 and 0.58 V. Pen clamped against the sensor
# (about 2.84 V at rest): the reading rose 0.07 V when the arm moved and fell
# only 0.1-0.2 V over the last 2-3 mm on the paper. The controller measures
# these drops from the highest reading it sees while seeking.
# December 9 (owner): higher touch threshold, debounced and held 1 s in the controller;
# in-air dips of 0.11 V were recorded, real touches dropped 0.3-0.58 V.
TOUCH_DROP_V=.2;HOLD_DROP_V=(.3,.8);OVERLOAD_DROP_V=1.


def air_baseline(server,duration=.5):
    seen={};start=time.monotonic()
    while len(seen)<8 or time.monotonic()-start<duration:
        sample=fresh_sensor(server);seen[sample['sequence']]=float(sample['filtered_voltage_v'])
        if time.monotonic()-start>duration+2.:raise RuntimeError('Force sensor too slow for an in-air reading before the stroke')
        time.sleep(.02)
    values=list(seen.values())[len(seen)//3:];baseline=float(np.median(values));spread=float(np.ptp(values))
    if spread>.08:raise RuntimeError(f'Pressure reading not steady before touch-down ({spread:.2f} V swing); no stroke sent')
    if baseline-OVERLOAD_DROP_V<.3:raise RuntimeError(f'In-air pressure reading {baseline:.2f} V leaves no room to sense touch; unload the pen')
    return baseline,spread


def referenced(request,baseline):
    r=copy.copy(request);r.contact_below_v=baseline-TOUCH_DROP_V;r.target_high_v=baseline-HOLD_DROP_V[0]
    r.target_low_v=baseline-HOLD_DROP_V[1];r.overload_below_v=baseline-OVERLOAD_DROP_V;return r


def trajectory_sampler(trajectory):
    points=trajectory.joint_trajectory.points;times=np.array([seconds(p) for p in points])
    coefficients=[segment_coefficients(a,b)[1] for a,b in zip(points,points[1:])]
    def at(t,derivative=0):
        index=min(len(points)-2,max(0,int(np.searchsorted(times,t,side='right')-1)))
        return evaluate(coefficients[index],float(np.clip(t-times[index],0,times[index+1]-times[index])),derivative)
    return at


def split_approach(trajectory,summary):
    offset=summary['trace_start_s'];approach=copy.deepcopy(trajectory);stroke=copy.deepcopy(trajectory)
    approach.joint_trajectory.points=[copy.deepcopy(p) for p in trajectory.joint_trajectory.points if seconds(p)<=offset+1e-8]
    stroke.joint_trajectory.points=[copy.deepcopy(p) for p in trajectory.joint_trajectory.points if seconds(p)>=offset-1e-8]
    if len(approach.joint_trajectory.points)<2 or len(stroke.joint_trajectory.points)<2:raise ValueError('Automatic pressure requires a separate checked pen-up approach and stroke')
    # The approach is its own controller goal: it must end exactly at rest on the
    # stroke's first point, or the trajectory controller rejects it at execution.
    end=approach.joint_trajectory.points[-1];first=stroke.joint_trajectory.points[0]
    if abs(seconds(end)-offset)>1e-8 or list(end.positions)!=list(first.positions) or any(end.velocities) or any(end.accelerations):
        raise ValueError('Pen-up approach does not end at rest at the stroke start; no force plan retained')
    for p in stroke.joint_trajectory.points:set_seconds(p,max(0.,seconds(p)-offset))
    return approach,stroke


def table_height(server):
    from .table_plane import default_path,validate
    path=Path(server.get_parameter('table_plane_config').value)
    if not path.exists() and not server.hardware:path=default_path(True)
    if not path.exists():raise ValueError('Automatic tabletop contact requires the saved table plane')
    data=json.loads(path.read_text())
    if server.hardware:
        validate(data,server.model)
        if not server.table_plane_active:raise ValueError('Activate the matching calibrated table before automatic contact')
    normal=np.asarray(data['fit']['normal'])
    if np.linalg.norm(normal-[0.,0.,1.])>.001:raise ValueError('Automatic pressure currently supports horizontal tabletop tests')
    return -float(data['fit']['offset_m'])


def check_contact(server,q,response,height):
    if response.valid:return
    if not response.contacts or any(not c.result for c in response.constraint_result):
        server.check_validity_response(response)
    tip=server.ik_solver.evaluate(q)[0][:3,3]
    # This is a per-state contact proof, not an ACM/table/arm exemption. Every
    # reported rigid-hand/arm/other-object collision still rejects the envelope.
    for c in response.contacts:
        pair={c.contact_body_1,c.contact_body_2}
        pos=np.array([c.position.x,c.position.y,c.position.z])
        if pair!={PAYLOAD_ID,'calibrated_table_patch'} or c.header.frame_id not in ('','base_link') or not math.isfinite(c.depth) or c.depth>.0015 or np.linalg.norm(pos-tip)>.004 or pos[2]<height-.0015:
            server.check_validity_response(response)


def validate_contacts(server,states,height):
    # Exact duplicates (each time row's grid states also appear among the
    # interpolation checks) need one check; first-occurrence order is kept.
    states=[list(q) for q in dict.fromkeys(tuple(map(float,q)) for q in states)]
    server.planning_step('Checking bounded nib/table contact corridor',0,len(states),'states')
    ready=getattr(server,'batch_validity_ready',None)  # absent on lightweight test doubles
    if ready is not None and ready():
        def check():
            if server.stop_requested or server.model_changed:raise RuntimeError('Stopped during force-envelope validation')
        for start in range(0,len(states),server.BATCH_STATES):
            check();chunk=states[start:start+server.BATCH_STATES]
            for q in chunk:server.check_bounds(q)
            for q,result in zip(chunk,server.check_state_batch(chunk,check)):check_contact(server,q,result,height)
            server.planning_step('Checking bounded nib/table contact corridor',start+len(chunk),len(states),'states')
        return
    from moveit_msgs.srv import GetStateValidity
    for start in range(0,len(states),4):
        if server.stop_requested or server.model_changed:raise RuntimeError('Stopped during force-envelope validation')
        futures=[]
        for q in states[start:start+4]:
            server.check_bounds(q);f=server.validity.call_async(GetStateValidity.Request(group_name='arm',robot_state=server.robot_state(q)))
            event=threading.Event();f.add_done_callback(lambda _,e=event:e.set());futures.append((q,f,event))
        for q,f,event in futures:
            if not event.wait(8.):raise RuntimeError('Force-envelope collision service timed out')
            check_contact(server,q,f.result(),height)
        if start%100==0:server.planning_step('Checking bounded nib/table contact corridor',start,len(states),'states')
    server.planning_step('Checking bounded nib/table contact corridor',len(states),len(states),'states')


def corridor_checks(server,at,grid,times,offsets,zero,validation_times,summary):
    """Check the additive reference the combined controller actually uses.

    At every 20 ms validation time and every offset level and level midpoint,
    the blended joint state must stay on the Cartesian corridor; in cruise, its
    surface speed (both normal-correction directions) is returned for the band
    check. Returns the states (time-major, level-minor) and the surface speeds.

    One array computation over all times and levels: the per-state arithmetic
    is that of the former per-sample loop, and the FK is the solver's batched
    ``evaluate_many``.
    """
    def stopped():
        if server.stop_requested or server.model_changed:raise RuntimeError('Stopped during pressure interpolation validation')
    stopped()
    levels=np.unique(np.r_[offsets,(offsets[:-1]+offsets[1:])/2])
    rows=np.clip(np.searchsorted(times,validation_times,side='right')-1,0,len(times)-2)
    fraction=(validation_times-times[rows])/(times[rows+1]-times[rows])
    columns=np.clip(np.searchsorted(offsets,levels,side='right')-1,0,len(offsets)-2)
    blend=(levels-offsets[columns])/(offsets[columns+1]-offsets[columns])
    nominal_q=np.array([at(t) for t in validation_times])
    base=(1-fraction)[:,None]*grid[rows,zero]+fraction[:,None]*grid[rows+1,zero]
    now,later=grid[rows],grid[rows+1]  # [time, offset, joint] at the bracketing rows
    lower=(1-blend)[None,:,None]*now[:,columns]+blend[None,:,None]*now[:,columns+1]
    upper=(1-blend)[None,:,None]*later[:,columns]+blend[None,:,None]*later[:,columns+1]
    states=nominal_q[:,None]+(1-fraction)[:,None,None]*lower+fraction[:,None,None]*upper-base[:,None]
    stopped()
    nominal_pose=server.ik_solver.evaluate_many(nominal_q)[0]
    pose,jacobian,_=server.ik_solver.evaluate_many(states.reshape(-1,6))
    pose=pose.reshape(len(validation_times),len(levels),4,4);jacobian=jacobian.reshape(len(validation_times),len(levels),3,6)
    target=nominal_pose[:,None,:3,3]+np.array([0.,0.,1.])*levels[None,:,None]
    distance=np.linalg.norm(pose[...,:3,3]-target,axis=-1)
    angle=np.arccos(np.clip(np.einsum('tli,ti->tl',pose[...,:3,2],nominal_pose[:,:3,2]),-1,1))
    if np.any(distance>.00015) or np.any(angle>.0015):raise ValueError('Force interpolation exceeds checked Cartesian corridor accuracy')
    surface_speeds=[]
    if summary:
        start=summary['cruise_start_s']-summary['trace_start_s'];end=summary['cruise_end_s']-summary['trace_start_s']
        cruise=(start<=validation_times)&(validation_times<=end)
        if np.any(cruise):
            r=rows[cruise];f=fraction[cruise][:,None,None]
            # Differentiate the actual additive reference, including both
            # time interpolation and either direction of normal correction.
            delta_t=(upper[cruise]-lower[cruise]-grid[r+1,zero][:,None]+grid[r,zero][:,None])/(times[r+1]-times[r])[:,None,None]
            delta_offset=((1-f)*(grid[r][:,columns+1]-grid[r][:,columns])+f*(grid[r+1][:,columns+1]-grid[r+1][:,columns]))/(offsets[columns+1]-offsets[columns])[None,:,None]
            nominal_rate=np.array([at(t,1) for t in validation_times[cruise]])[:,None]
            for normal_rate in (-.0003,0.,.0003):  # the correction speed sent below
                tangent=np.einsum('tlij,tlj->tli',jacobian[cruise],nominal_rate+delta_t+delta_offset*normal_rate)[...,:2]
                surface_speeds.extend(np.linalg.norm(tangent,axis=-1).ravel().tolist())
    return states.reshape(-1,6).tolist(),surface_speeds


def build_envelope(server,stroke,velocity_scale=1.,acceleration_scale=1.,summary=None):
    from pinchy_force.feedback import sensor_identity
    sensor=fresh_sensor(server);identity=sensor_identity(sensor)
    if sensor.get('state')=='overload':raise ValueError('Unload the pen before automatic contact preview')
    bands=sensor.get('bands',{})
    if not all(k in bands for k in ('target_low_v','target_high_v','contact_below_v','overload_below_v')):raise ValueError('Force monitor pressure bands unavailable')
    height=table_height(server);at=trajectory_sampler(stroke);duration=seconds(stroke.joint_trajectory.points[-1])
    # The controller blends linearly between precomputed (time, push depth) joint states.
    # A tilted pen (drag tilt 10-15 deg, December 9) bends that blend beyond the checked
    # 0.15 mm / 0.086 deg corridor at the default 0.12 s x 1 mm grid, so a failing
    # check is retried on a finer grid. The accuracy limits themselves are unchanged.
    for attempt,(row_step,depth_step) in enumerate(((.12,.001),(.06,.0005))):
      try:
        times=np.linspace(0,duration,max(2,math.ceil(duration/row_step)+1))
        nominal=np.array([at(t) for t in times]);poses=[server.ik_solver.evaluate(q)[0] for q in nominal]
        if np.ptp([p[2,3] for p in poses])>.0003:raise ValueError('Automatic pressure requires a horizontal tabletop stroke')
        if any(p[2,2]>-math.cos(math.radians(16)) for p in poses):raise ValueError('Automatic tabletop pressure requires the pen within 16 degrees of vertical')
        # At most 12 mm inward seek, 2 mm outward; nib compression allowance is
        # limited to the first 1.5 mm and separately checked against contact geometry.
        # Widened December 8 at the owner's request to the controller's own caps: 12 mm inward, 2 mm outward.
        minimum=max(-.012,height-min(p[2,3] for p in poses)-.001)
        if minimum>=-.0002:raise ValueError('Stroke is already below the bounded tabletop contact corridor')
        offsets=np.unique(np.r_[np.linspace(minimum,0,math.ceil(-minimum/depth_step)+1),.0005,.001,.002])
        zero=int(np.where(offsets==0)[0][0])
        # Rows are independent; see envelope_grid for the worker pool and why its
        # grid is identical to the in-process one.
        server.planning_step('Building continuous pressure correction branch',0,len(times),'time rows')
        grid=build_grid(server,times,nominal,poses,offsets,zero);states=grid.reshape(-1,6).tolist()
        server.planning_step('Building continuous pressure correction branch',len(times),len(times),'time rows')
        # Check the actual additive reference used by the combined controller at
        # temporal/offset midpoints too, retaining the nominal JTC polynomial path.
        validation_times=np.unique(np.r_[np.arange(0,duration,.02),duration])
        server.planning_step('Checking pressure correction geometry and surface speed',0,len(validation_times),'time samples')
        checks,surface_speeds=corridor_checks(server,at,grid,times,offsets,zero,validation_times,summary)
        server.planning_step('Checking pressure correction geometry and surface speed',len(validation_times),len(validation_times),'time samples')
        if summary:
            band=summary['speed_range'];maximum=summary['requested_tcp_speed_m_s']
            low,high=(band['minimum_m_s'],band['maximum_m_s']) if band['enabled'] else (maximum*.95,maximum*1.05)
            if not surface_speeds or min(surface_speeds)<low-1e-7 or max(surface_speeds)>high+1e-7:
                raise ValueError('Pressure correction corridor leaves the requested surface-speed band; no force plan retained')
        break
      except ValueError as error:
        if attempt or not any(k in str(error) for k in ('corridor accuracy','surface-speed band')):raise
        server.get_logger().warning(f'{error}; retrying on a finer pressure grid')
    validate_contacts(server,states+checks,height)
    if sensor_identity(fresh_sensor(server))!=identity:raise RuntimeError('Force monitor changed during corridor preview; replan')
    r=ConfigureForce.Request(command='configure',token=uuid.uuid4().hex,nominal=copy.deepcopy(stroke.joint_trajectory),
        times=times.tolist(),offsets=offsets.tolist(),positions=grid.ravel().tolist(),hardware=server.hardware,
        session_id=identity['session_id'],profile_id=identity['profile_id'],calibration_id=str(identity['calibration_id'] or ''),
        target_low_v=bands['target_low_v'],target_high_v=bands['target_high_v'],contact_below_v=bands['contact_below_v'],overload_below_v=bands['overload_below_v'],
        # Correction was 0.2 mm/s with gain 0.0004 m/s/V; a 100 mm circle on a table tilted
        # about 1.8 degrees needs up to ~0.5 mm/s of height change, and contact was lost
        # within a second (December 8). All values stay inside the controller's caps.
        # December 9: drawing correction slowed to 0.3 mm/s and bounded in the controller to
        # 3 mm deeper / 1.5 mm shallower than the depth after the 1 s hold.
        # 1 mm/s seek: the recorded reading stayed within 0.01 V at this speed on
        # December 8. The controller accepts up to 2 mm/s.
        seek_speed=.001,correction_speed=.0003,correction_acceleration=.006,gain=.003,stale_s=.15,acquire_timeout=45.,recovery_timeout=5.)
    for field,key in [('lower','lower'),('upper','upper'),('velocity','velocity'),('acceleration','acceleration')]:setattr(r,field,[float(server.limits[n][key]) for n in JOINTS])
    r.velocity=[v*velocity_scale for v in r.velocity];r.acceleration=[a*acceleration_scale for a in r.acceleration]
    return dict(request=r,identity=identity,table_height_m=height,states_checked=len(states)+len(checks),
        modeled_surface_min_m_s=min(surface_speeds) if surface_speeds else None,modeled_surface_max_m_s=max(surface_speeds) if surface_speeds else None)


def execute_force(server,handle,record,force,stroke):
    from .job_operations import awaited,guard
    record=dict(record,force_reference=force['identity'])
    fresh_sensor(server)
    guard(server,handle,record,True)
    if not server.force_config.service_is_ready():raise RuntimeError('Combined pressure controller unavailable; restart the normal application after rebuilding')
    baseline,spread=air_baseline(server);request=referenced(force['request'],baseline)
    server.get_logger().info('FORCE_BASELINE '+json.dumps(dict(token=request.token,baseline_v=baseline,spread_v=spread,touch_below_v=request.contact_below_v,
        hold_v=[request.target_low_v,request.target_high_v],overload_below_v=request.overload_below_v)))
    response=awaited(server,server.force_config.call_async(request),handle,record,timeout=8,required_sensor=True)
    if not response.success:raise RuntimeError(response.message)
    # Once armed, the real-time controller checks fresh typed samples and the
    # bound identities every update. A delayed Python JSON observer must not
    # overrule that direct sensor watchdog with an older cached copy.
    runtime_record=dict(record);runtime_record.pop('force_reference',None)
    goal=FollowJointTrajectory.Goal(trajectory=copy.deepcopy(stroke.joint_trajectory));goal.trajectory.header.frame_id='force:'+force['request'].token
    # The normal offset intentionally changes joint endpoints. The combined
    # controller enforces its checked bounds/rates; completion also waits for
    # automatic unload and return to the previewed nominal endpoint.
    goal.goal_tolerance=[JointTolerance(name=n,position=-1.) for n in JOINTS]
    server.goal_dispatched=True
    server.controller_goal=awaited(server,server.controller.send_goal_async(goal),handle,runtime_record)
    if not server.controller_goal.accepted:raise RuntimeError('Combined controller rejected force stroke')
    result=server.controller_goal.get_result_async();deadline=time.monotonic()+seconds(stroke.joint_trajectory.points[-1])+120.;scene_at=time.monotonic()
    while True:
        guard(server,handle,runtime_record)
        state=server.force_control_state
        if state.get('token')==force['request'].token:
            if time.monotonic()-server.force_control_at>.5:raise RuntimeError('Combined pressure controller status stale')
            server.stage=state.get('phase','automatic pressure')
            if state.get('error'):raise RuntimeError('Automatic pressure stopped: '+state['error'])
            handle.publish_feedback(ExecutePlan.Feedback(stage=server.stage,progress=min(.99,state.get('trajectory_time',0.)/max(.01,seconds(stroke.joint_trajectory.points[-1])))))
            if state.get('phase')=='complete' and result.done():break
        if result.done() and (result.result().status!=4 or result.result().result.error_code!=0):raise RuntimeError('Pressure controller: '+result.result().result.error_string)
        if time.monotonic()>deadline:raise RuntimeError('Automatic pressure stroke timed out')
        if time.monotonic()-scene_at>.5:
            if server.scene_digest()!=record['scene']:raise RuntimeError('Scene changed during automatic pressure')
            scene_at=time.monotonic()
        time.sleep(.02)
    guard(server,handle,runtime_record)
    return dict(phase='complete',normal_offset_m=state.get('normal_offset'),automatic_pressure=True)
