"""Checked tabletop correction corridor and one combined-controller dispatch.

The controller follows one timed stroke; it does not receive a goal per sample.
Only bounded nib contacts with the selected calibrated table are permitted.
"""
import copy,json,math,os,threading,time,uuid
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
# December 9 (night), from the slope runs (docs/force_control_spring_plateau.md): the reading falls
# 3.41 -> ~2.72 V over the first 1-2 mm of contact, then only ~0.03 V/mm across the spring block's
# ~5 mm travel; the block can also stay stuck pressed in the air (2.75-2.93 V recorded).
# - Touch is a 0.10 V fall from the in-air reading just before the stroke (owner: 0.10 V, held
#   0.1 s, then the 1 s hold), so it is still seen when the block is stuck.
# - How hard is judged from FREE air (the sensor's nominal 3.41 V), never from a stuck reading:
#   the former 0.22-0.45 V band below a stuck 2.91 V baseline lay below the spring plateau and
#   was only reached 3.9 mm past the face.
# - After touch the pen is pressed a set distance into the spring (PRESS_AFTER_TOUCH_M) and that
#   depth is held; 'band' (pressure) also pushes deeper once the load lightens toward the edge.
# - December 9 (owner, after the 10:51 run): the 1.5 mm press drove the pen to ~2.7 V and pulled
#   the paper; a pen that landed on the paper during the approach set touch at 2.60 V and was
#   pushed to the end of travel. Stay light, in about 3.1-3.3 V: every threshold now comes from
#   free air, touch and "light" both at 0.10 V below it, back off at 3.10 V, no press after touch.
TOUCH_DROP_V=.10
LIGHT_DROP_V=.11          # lighter than free-0.11 V -> push deeper (just under touch)
NEAR_OVERLOAD_DROP_V=.31  # 'band': heavier than free-0.31 V (3.10 V) -> back off
TOUCH_HOLD_BACKOFF_DROP_V=.90   # 'touch' (hold the depth): back off only near overload
OVERLOAD_DROP_V=1.        # stop
PRESS_AFTER_TOUCH_M=dict(band=0.,touch=0.)
STUCK_WARNING_V=.15


def free_air(sample,baseline):
    """The free-air reading: the sensor's nominal excitation when it reports one, else the baseline."""
    nominal=sample.get('nominal_excitation_v') if isinstance(sample,dict) else None
    if isinstance(nominal,(int,float)) and math.isfinite(nominal) and 3.<=nominal<=3.6:return max(float(baseline),float(nominal))
    return float(baseline)


def air_baseline(server,duration=.5,attempts=4):
    # Owner, December 9: an unsteady in-air reading (a spring block letting go while sampled) is
    # sampled again instead of stopping the drawing; after `attempts` the last median is used.
    for attempt in range(attempts):
        seen={};start=time.monotonic()
        while len(seen)<8 or time.monotonic()-start<duration:
            sample=fresh_sensor(server);seen[sample['sequence']]=float(sample['filtered_voltage_v'])
            if time.monotonic()-start>duration+2.:raise RuntimeError('Force sensor too slow for an in-air reading before the stroke')
            time.sleep(.02)
        values=list(seen.values())[len(seen)//3:];baseline=float(np.median(values));spread=float(np.ptp(values))
        if spread<=.08:break
        server.get_logger().warning(f'Pressure reading not steady before touch-down ({spread:.2f} V swing); '+('sampling again' if attempt<attempts-1 else f'using its median {baseline:.2f} V'))
    if baseline-OVERLOAD_DROP_V<.3:raise RuntimeError(f'In-air pressure reading {baseline:.2f} V leaves no room to sense touch; unload the pen')
    return baseline,spread


STUCK_WAIT_S=3.
STUCK_REFUSE_DROP_V=.08   # in the air before the approach, this far below free air: the block is stuck


def check_in_air(server):
    """Before a pressure stroke's pen-up approach (pen still in the air): wait for a spring block stuck pressed, then warn.

    Touch is judged from free air (3.31 V), so a stuck block would read as touching and the stroke
    would be drawn in the air. Returns (reading, free air)."""
    # Owner, December 9: do not stop the drawing for this. Wait up to STUCK_WAIT_S for the block to let go;
    # if it does not, carry on with a warning: the controller draws from 1 mm past the touch and pushes
    # back to the paper once the block releases (reading light).
    deadline=time.monotonic()+STUCK_WAIT_S
    while True:
        baseline,_=air_baseline(server);free=free_air(fresh_sensor(server),baseline)
        if free-baseline<=STUCK_REFUSE_DROP_V or time.monotonic()>deadline:break
        time.sleep(.2)
    if free-baseline>STUCK_REFUSE_DROP_V:
        server.get_logger().warning(f'The pen reads {baseline:.2f} V in the air before the stroke ({free-baseline:.2f} V below free air {free:.2f} V): '
            'its spring block looks stuck pressed; drawing anyway. Tap the holder to free it')
    return baseline,free


def referenced(request,baseline,free=None,hold='band',press=None):
    """Controller thresholds for one stroke, all from free air (the pre-stroke reading may already be pressed)."""
    free=float(baseline) if free is None else max(float(free),float(baseline))
    contact=free-TOUCH_DROP_V;overload=free-OVERLOAD_DROP_V;high=free-LIGHT_DROP_V
    low=free-(TOUCH_HOLD_BACKOFF_DROP_V if hold=='touch' else NEAR_OVERLOAD_DROP_V)
    if not overload<low<high<contact:raise RuntimeError(f'Pressure thresholds out of order for free air {free:.2f} V')
    r=copy.copy(request);r.contact_below_v=contact;r.target_high_v=high;r.target_low_v=low;r.overload_below_v=overload
    r.press_after_touch_m=float(PRESS_AFTER_TOUCH_M.get(hold,0.) if press is None else press);return r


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


class Surface:
    """Where the pen may touch: the calibrated table (default) or one face of a scene object.

    ``normal`` points out of the surface; ``offset_m`` is normal·x on the surface. Pressure
    offsets move the tip along ``normal`` (negative = into the surface). ``max_depth_m`` is how
    far the pen alone may reach past the modeled surface: the table keeps its former 1.5 mm;
    an object face allows a few millimetres for placement error, pen only, that object only.
    """
    def __init__(self,normal=(0.,0.,1.),offset_m=0.,object_id='calibrated_table_patch',max_depth_m=.0015,seek_past_m=.001,name='table',mesh=False):
        n=np.asarray(normal,dtype=float);norm=float(np.linalg.norm(n))
        if not math.isfinite(norm) or norm<1e-9:raise ValueError('Pressure surface normal must be nonzero')
        self.normal=n/norm;self.offset_m=float(offset_m);self.object_id=str(object_id);self.max_depth_m=float(max_depth_m);self.seek_past_m=float(seek_past_m);self.name=name
        # Mesh objects: MoveIt reports a mesh-mesh contact at a triangle vertex, which can be
        # centimetres from the actual overlap, so depth is judged from the tip's own pose.
        self.mesh=bool(mesh)
    def height(self,point):return float(self.normal@np.asarray(point,dtype=float))


# An object face's modeled placement can be off by a few millimetres: the controller may seek
# this far past the modeled face, and the pen (only) may enter that object this deep in checks.
# December 9 (night): +1 mm each, so a touch up to ~3 mm past the face still leaves room for the
# 1.5 mm press into the spring block (the block itself travels ~5 mm). Margin between them unchanged.
OBJECT_SEEK_PAST_M=.005
OBJECT_MAX_DEPTH_M=.0065


def surface_from(server,data=None):
    """The table, or the object face named by a job's ``pressure_surface``."""
    if not data:return Surface(offset_m=table_height(server))
    normal=np.asarray(data['normal'],dtype=float)
    object_id=str(data['object_id'])
    known=getattr(server,'scene_object_ids',None)
    if callable(known) and object_id not in known():raise ValueError(f'Pressure surface object {object_id} is not in the planning scene; show the object first')
    return Surface(normal,float(data['offset_m']),object_id,OBJECT_MAX_DEPTH_M,OBJECT_SEEK_PAST_M,str(data.get('name',object_id)),mesh=True)


def check_contact(server,q,response,height):
    if response.valid:return
    if not response.contacts or any(not c.result for c in response.constraint_result):
        server.check_validity_response(response)
    surface=height if isinstance(height,Surface) else Surface(offset_m=height)
    tip_pose=server.ik_solver.evaluate(q)[0];tip=tip_pose[:3,3];pen=tip_pose[:3,2]
    # This is a per-state contact proof, not an ACM/table/arm exemption. Every
    # reported rigid-hand/arm/other-object collision still rejects the envelope.
    for c in response.contacts:
        pair={c.contact_body_1,c.contact_body_2}
        pos=np.array([c.position.x,c.position.y,c.position.z])
        if pair!={PAYLOAD_ID,surface.object_id} or c.header.frame_id not in ('','base_link') or not math.isfinite(c.depth):
            server.check_validity_response(response)
        # The pen touching the drawing surface: explain which limit the deepest search state breaks.
        if surface.mesh:
            # A convex object lies behind its face plane, and the pen stays within 16° of
            # the face normal with the tip over the face, so only the tip region can meet it.
            below=surface.offset_m-surface.height(tip);away=0.
        else:below=surface.offset_m-surface.height(pos);away=float(np.linalg.norm(pos-tip))
        if c.depth>surface.max_depth_m or away>.0025+surface.max_depth_m or below>surface.max_depth_m:
            raise RuntimeError(f'Pressure search would push the pen too far into the {surface.name}: contact depth {c.depth*1000:.1f} mm, '
                f'{below*1000:.1f} mm past the modeled face, {away*1000:.1f} mm from the tip (limits {surface.max_depth_m*1000:.1f}, '
                f'{surface.max_depth_m*1000:.1f}, {(.0025+surface.max_depth_m)*1000:.1f} mm). The pen body, not the tip, may be touching: use less drag tilt or a smaller seek range. '
                f'[tip {surface.height(tip)*1000-surface.offset_m*1000:+.1f} mm from the face at {np.round(tip*1000,1).tolist()} mm, contact at {np.round(pos*1000,1).tolist()} mm, '
                f'pen {math.degrees(math.acos(float(np.clip(-pen@surface.normal,-1,1)))):.1f}° from the face normal]')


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


def corridor_checks(server,at,grid,times,offsets,zero,validation_times,summary,normal=(0.,0.,1.)):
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
    normal=np.asarray(normal,dtype=float)
    target=nominal_pose[:,None,:3,3]+normal*levels[None,:,None]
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
            dump={}
            for normal_rate in (-.0003,0.,.0003):  # the correction speed sent below
                velocity=np.einsum('tlij,tlj->tli',jacobian[cruise],nominal_rate+delta_t+delta_offset*normal_rate)
                tangent=velocity-np.einsum('tli,i->tl',velocity,normal)[...,None]*normal  # along the surface
                speeds=np.linalg.norm(tangent,axis=-1);dump[f'rate_{normal_rate:+.4f}']=speeds
                surface_speeds.extend(speeds.ravel().tolist())
            if os.environ.get('PINCHY_CORRIDOR_DUMP'):  # debugging aid: per time/level surface speeds
                nominal_speed=np.linalg.norm(np.einsum('tij,tj->ti',server.ik_solver.evaluate_many(nominal_q[cruise])[1],nominal_rate[:,0]),axis=-1)
                np.savez(Path(os.environ['PINCHY_CORRIDOR_DUMP'])/f'corridor_{time.strftime("%H%M%S")}.npz',times=validation_times[cruise],levels=levels,
                         nominal_speed=nominal_speed,**dump)
    return states.reshape(-1,6).tolist(),surface_speeds


def build_envelope(server,stroke,velocity_scale=1.,acceleration_scale=1.,summary=None,surface=None):
    from pinchy_force.feedback import sensor_identity
    sensor=fresh_sensor(server);identity=sensor_identity(sensor)
    if sensor.get('state')=='overload':raise ValueError('Unload the pen before automatic contact preview')
    bands=sensor.get('bands',{})
    if not all(k in bands for k in ('target_low_v','target_high_v','contact_below_v','overload_below_v')):raise ValueError('Force monitor pressure bands unavailable')
    surface=surface if isinstance(surface,Surface) else surface_from(server,surface);normal=surface.normal;height=surface.offset_m
    at=trajectory_sampler(stroke);duration=seconds(stroke.joint_trajectory.points[-1])
    # The controller blends linearly between precomputed (time, push depth) joint states.
    # A tilted pen (drag tilt 10-15 deg, December 9) bends that blend beyond the checked
    # 0.15 mm / 0.086 deg corridor at the default 0.12 s x 1 mm grid, so a failing
    # check is retried on a finer grid. The accuracy limits themselves are unchanged.
    for attempt,(row_step,depth_step) in enumerate(((.12,.001),(.06,.0005))):
      try:
        times=np.linspace(0,duration,max(2,math.ceil(duration/row_step)+1))
        nominal=np.array([at(t) for t in times]);poses=[server.ik_solver.evaluate(q)[0] for q in nominal]
        # The planned tip path is horizontal; this measures the timed joint trajectory's own
        # tip-height ripple. With drag tilt the wrist turns continuously and joint-space
        # timing leaves more ripple than the former 0.3 mm limit (December 9, 10-15 deg).
        # Up to 1 mm is accepted: the pressure offsets are applied relative to this same
        # nominal trajectory, so the ripple is part of what the force correction follows.
        heights=[surface.height(p[:3,3]) for p in poses];ripple=float(np.ptp(heights))
        if ripple>.001:raise ValueError(f'Automatic pressure needs the stroke to lie on the {surface.name} surface; the timed path tip distance from it varies by {ripple*1000:.2f} mm (limit 1.0 mm)')
        if ripple>.0003:server.get_logger().warning(f'Pressure stroke tip height ripple {ripple*1000:.2f} mm (drag tilt); accepted up to 1.0 mm')
        if any(-(p[:3,2]@normal)<math.cos(math.radians(16)) for p in poses):raise ValueError(f'Automatic pressure requires the pen within 16 degrees of the {surface.name} surface normal')
        # At most 12 mm inward seek, 2 mm outward; nib compression allowance is
        # limited to the first 1.5 mm and separately checked against contact geometry.
        # Widened December 8 at the owner's request to the controller's own caps: 12 mm inward, 2 mm outward.
        minimum=max(-.012,height-min(heights)-surface.seek_past_m)
        if minimum>=-.0002:raise ValueError('Stroke is already below the bounded tabletop contact corridor')
        offsets=np.unique(np.r_[np.linspace(minimum,0,math.ceil(-minimum/depth_step)+1),.0005,.001,.002])
        zero=int(np.where(offsets==0)[0][0])
        # Rows are independent; see envelope_grid for the worker pool and why its
        # grid is identical to the in-process one.
        server.planning_step('Building continuous pressure correction branch',0,len(times),'time rows')
        grid=build_grid(server,times,nominal,poses,offsets,zero,normal=normal);states=grid.reshape(-1,6).tolist()
        server.planning_step('Building continuous pressure correction branch',len(times),len(times),'time rows')
        # Check the actual additive reference used by the combined controller at
        # temporal/offset midpoints too, retaining the nominal JTC polynomial path.
        validation_times=np.unique(np.r_[np.arange(0,duration,.02),duration])
        server.planning_step('Checking pressure correction geometry and surface speed',0,len(validation_times),'time samples')
        checks,surface_speeds=corridor_checks(server,at,grid,times,offsets,zero,validation_times,summary,normal)
        server.planning_step('Checking pressure correction geometry and surface speed',len(validation_times),len(validation_times),'time samples')
        if summary:
            band=summary['speed_range'];maximum=summary['requested_tcp_speed_m_s']
            low,high=(band['minimum_m_s'],band['maximum_m_s']) if band['enabled'] else (maximum*.95,maximum*1.05)
            # A short stroke with no constant-speed interior has nothing to hold in the band.
            if surface_speeds and (min(surface_speeds)<low-1e-7 or max(surface_speeds)>high+1e-7):
                raise ValueError(f'Pressure correction corridor leaves the requested surface-speed band: {min(surface_speeds)*1000:.2f}..{max(surface_speeds)*1000:.2f} mm/s '
                    f'against {low*1000:.2f}..{high*1000:.2f} mm/s; no force plan retained')
        break
      except ValueError as error:
        if attempt or not any(k in str(error) for k in ('corridor accuracy','surface-speed band')):raise
        server.get_logger().warning(f'{error}; retrying on a finer pressure grid')
    validate_contacts(server,states+checks,surface)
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
        # December 9 (night): with the pen pressed into the spring block, deeper costs little load
        # (~0.03 V/mm), so lost contact is corrected at the controller's 1 mm/s cap (the smiley's
        # mouth needed ~2 mm more depth over 3 s: 0.3 mm/s left the pen off the paper for 2 s).
        # December 9 (owner band 3.10-3.30 V, the steep first ~0.5 mm of contact, ~0.46 V/mm): a face
        # falling away 2-3 mm along a stroke needs the full 1 mm/s from a slightly light reading, so the
        # gain is the controller's cap (1 mm/s at 0.1 V light) and contact is judged over 0.3 s, not 0.5 s.
        # Offline (tools/force_law_sim.cpp, 80 ms servo lag, false releases): <= 0.8 % off the paper,
        # 0.1-1.5 mm into the spring; gain 0.003 / 0.5 s left the pen off the paper 10-60 % there.
        seek_speed=.001,correction_speed=.001,correction_acceleration=.01,gain=.01,stale_s=.15,acquire_timeout=45.,recovery_timeout=5.,drawing_window_s=.3)
    for field,key in [('lower','lower'),('upper','upper'),('velocity','velocity'),('acceleration','acceleration')]:setattr(r,field,[float(server.limits[n][key]) for n in JOINTS])
    r.velocity=[v*velocity_scale for v in r.velocity];r.acceleration=[a*acceleration_scale for a in r.acceleration]
    return dict(request=r,identity=identity,table_height_m=height,surface=dict(name=surface.name,object_id=surface.object_id,normal=surface.normal.tolist(),offset_m=height),states_checked=len(states)+len(checks),
        modeled_surface_min_m_s=min(surface_speeds) if surface_speeds else None,modeled_surface_max_m_s=max(surface_speeds) if surface_speeds else None)


FIXED_PRESS_M=.0025     # fixed-depth mode: tip this far past the calibrated face. Dec 9 slope runs: first contact 0-3 mm past it, ~0.03 V per mm there, so 2.5 mm is still light
FIXED_DESCENT_M_S=.002


def fixed_depth_trajectory(server,stroke,envelope,press_m=FIXED_PRESS_M):
    """Owner request (Dec 9): trace the calibrated face at a fixed depth with no pressure control.

    Uses the envelope's collision/contact-checked grid (time x depth along the face normal):
    each row is blended to the depth that puts the tip `press_m` past the face. The pen lowers
    along the normal at the stroke start, follows the stroke timing, and lifts back to the
    nominal end, so the endpoints match the previewed stroke exactly."""
    from trajectory_msgs.msg import JointTrajectoryPoint
    r=envelope['request'];times=np.asarray(r.times,float);offsets=np.asarray(r.offsets,float)
    grid=np.asarray(r.positions,float).reshape(len(times),len(offsets),6)
    normal=np.asarray(envelope['surface']['normal'],float);face=float(envelope['surface']['offset_m'])
    zero=int(np.argmin(np.abs(offsets)))
    rows=[]
    for i in range(len(times)):
        height=float(normal@server.ik_solver.evaluate(grid[i,zero])[0][:3,3])
        want=face-press_m-height
        if not offsets[0]-1e-9<=want<=offsets[-1]+1e-9:raise ValueError(f'Fixed depth {want*1000:.1f} mm is outside the checked contact corridor')
        rows.append(np.array([np.interp(want,offsets,grid[i,:,j]) for j in range(6)]))
    rows=np.array(rows);first=np.asarray(stroke.joint_trajectory.points[0].positions,float);last=np.asarray(stroke.joint_trajectory.points[-1].positions,float)
    depth=float(abs(face-press_m-normal@server.ik_solver.evaluate(first)[0][:3,3]));down=max(1.,depth/FIXED_DESCENT_M_S)
    velocities=np.gradient(rows,times,axis=0);velocities[0]=velocities[-1]=0.
    points=[(0.,first,np.zeros(6)),(down,rows[0],np.zeros(6)),(down+.3,rows[0],np.zeros(6))]
    points+=[(down+.3+t,q,v) for t,q,v in zip(times[1:],rows[1:],velocities[1:])]
    end=points[-1][0];points+=[(end+.3,rows[-1],np.zeros(6)),(end+.3+down,last,np.zeros(6))]
    result=copy.deepcopy(stroke);result.joint_trajectory.points=[]
    for t,q,v in points:
        p=JointTrajectoryPoint(positions=[float(x) for x in q],velocities=[float(x) for x in v],accelerations=[0.]*6);set_seconds(p,t)
        result.joint_trajectory.points.append(p)
    return result


def execute_force(server,handle,record,force,stroke):
    from .job_operations import awaited,guard
    record=dict(record,force_reference=force['identity'])
    fresh_sensor(server)
    guard(server,handle,record,True)
    if not server.force_config.service_is_ready():raise RuntimeError('Combined pressure controller unavailable; restart the normal application after rebuilding')
    baseline,spread=air_baseline(server);free=free_air(fresh_sensor(server),baseline)
    request=referenced(force['request'],baseline,free,force.get('hold','band'),force.get('press_m'))
    if free-baseline>STUCK_WARNING_V:server.get_logger().warning(f'Pen reads {baseline:.2f} V before the stroke ({free-baseline:.2f} V below free air): already on the paper (it backs off to the band) or the spring block is stuck pressed (push and release it)')
    server.get_logger().info('FORCE_BASELINE '+json.dumps(dict(token=request.token,baseline_v=baseline,free_air_v=free,spread_v=spread,touch_below_v=request.contact_below_v,
        hold_v=[request.target_low_v,request.target_high_v],overload_below_v=request.overload_below_v,press_after_touch_m=request.press_after_touch_m,hold=force.get('hold','band'))))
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
