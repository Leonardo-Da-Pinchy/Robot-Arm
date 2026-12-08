"""Explicit pickup lift, fixed-position levelling and straight joint staging.

Only trajectory construction/validation. No action, PWM or hardware ownership.
"""
import copy,json,math,time
from pathlib import Path
import numpy as np
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from pinchy_bringup.control_contract import JOINTS
from .geometry import prepare_trajectory,sampled_positions,validate_cartesian_shape,set_seconds,seconds

ROOT=Path(__file__).resolve().parents[3]

def defaults():return json.loads((ROOT/'calibration/pickup_transit.json').read_text())

def note_joint_validation(server,trajectory,parts=None):
    """Reuse exact checks only inside the current immutable preview request."""
    context=getattr(server,'joint_validation_context',None)
    if not context or context['request_id']!=server.request_id or context['model']!=server.model:return
    digest=lambda path:server.validation_digest(path,context['scene'])
    if parts is None or all(digest(path) in context['checked'] for path in parts):context['checked'].add(digest(trajectory))

def stopped_transit(trajectory,limits):
    """Explicitly stop a pen-up route, then revalidate its changed spline.

    Endpoint acceleration from MoveIt is unsuitable for adjoining a gripper
    dwell. Changing the endpoint derivative changes its adjacent interval, so
    callers must collision-check the resulting interpolation before dispatch.
    Never apply this to a timed drawing stroke.
    """
    result=copy.deepcopy(trajectory)
    if not result.joint_trajectory.points:raise ValueError('Empty pickup pen-up route')
    if len(result.joint_trajectory.points)==1:
        point=copy.deepcopy(result.joint_trajectory.points[0]);set_seconds(point,seconds(point)+.1);result.joint_trajectory.points.append(point)
    for point in result.joint_trajectory.points:
        if not point.velocities:point.velocities=[0.]*6
        if not point.accelerations:point.accelerations=[0.]*6
    for point in (result.joint_trajectory.points[0],result.joint_trajectory.points[-1]):
        point.velocities=[0.]*6
        point.accelerations=[0.]*6
    return prepare_trajectory(result,limits,.1,.1)

def joint_line(server,start,end):
    """q(s)=start+s*(end-start), smooth quintic timing; no IK/wrap shortcut."""
    server.valid(start);server.valid(end)
    delta=np.abs(np.array(end)-start)
    config=defaults();speed=math.radians(config.get('joint_speed_deg_s',60.));acceleration=math.radians(config.get('joint_acceleration_deg_s2',180.))
    if not math.isfinite(speed) or not math.isfinite(acceleration) or speed<=0 or acceleration<=0:raise ValueError('Handling joint speed/acceleration must be finite and positive')
    v=np.array([min(server.limits[n]['velocity'],speed) for n in JOINTS])
    a=np.array([min(server.limits[n]['acceleration'],acceleration) for n in JOINTS])
    duration=max(.1,float(np.max(1.875*delta/v)),float(np.sqrt(np.max(5.773503*delta/a))))*1.1
    ns=round(duration*1e9);result=RobotTrajectory();result.joint_trajectory.joint_names=list(JOINTS)
    result.joint_trajectory.points=[JointTrajectoryPoint(positions=list(q),velocities=[0.]*6,accelerations=[0.]*6,time_from_start=t) for q,t in [(start,Duration()),(end,Duration(sec=ns//10**9,nanosec=ns%10**9))]]
    result=prepare_trajectory(result,server.limits,rescale=False)
    server.validate_states(sampled_positions(result),lambda:server.stop_requested or server.model_changed)
    note_joint_validation(server,result)
    return result

def table_z(server):
    path=Path(server.get_parameter('table_plane_config').value)
    if not path.exists() and not server.hardware:path=ROOT/'calibration/table_plane.json'
    data=json.loads(path.read_text())
    if not data.get('activated'):raise ValueError('Pickup staging requires an activated calibrated table')
    normal=np.array(data['fit']['normal']);offset=data['fit']['offset_m']
    if normal.shape!=(3,) or np.linalg.norm(normal-[0,0,1])>1e-5:raise ValueError('Pickup staging requires the horizontal table profile')
    if server.hardware and not server.table_plane_active:raise ValueError('Measured table is not active in the collision scene')
    return -float(offset)

def staging(server,settings):
    degrees=settings['staging_joint_deg'] or defaults()['staging_joint_deg'];q=list(map(math.radians,degrees));server.valid(q)
    if abs(q[4])>1e-8:raise ValueError('Pickup staging wrist_roll (joint 5) must be zero')
    pose=server.ik_solver.evaluate(q)[0]
    if abs(pose[2,2])>math.sin(math.radians(1)):raise ValueError('Staging pen must be horizontal (within one degree)')
    if pose[2,3]<table_z(server)+settings['clearance_height_m']-.0002:raise ValueError('Staging pose is below the requested table clearance')
    # A fixed nominal point above the rack, rather than a new runtime IK target.
    from .geometry import forward_kinematics
    rack=np.array([forward_kinematics(server.root,dict.fromkeys(JOINTS,0.),'pen_hole_'+str(i)+'_tip')[:3,3] for i in (1,2,3)])
    if np.any(pose[:2,3]<rack[:,:2].min(axis=0)-.06) or np.any(pose[:2,3]>rack[:,:2].max(axis=0)+.06):raise ValueError('Staging pose is not above the rack envelope')
    server.validate_states([q]);return q,pose

def departure(server,start,settings,stage_pose):
    """Lift with fixed XY/orientation first; level in place only at clearance."""
    from .job_planning import stamped
    current=server.ik_solver.evaluate(start)[0];target=current.copy()
    target[2,3]=max(current[2,3],table_z(server)+settings['clearance_height_m'])
    legs=[];q=list(start)
    if target[2,3]-current[2,3]>1e-5:
        path,_,_=server.trace_paths(q,[stamped(target)],'full','polyline',[False],.02,.03,.2,.2,False,False,0.)
        legs.append(('vertical clearance lift',path));q=list(path.joint_trajectory.points[-1].positions)
    now=server.ik_solver.evaluate(q)[0]
    if abs(now[2,2])>1e-5:
        level=now.copy();axis=now[:3,2].copy();axis[2]=0.
        if np.linalg.norm(axis)<1e-5:axis=stage_pose[:3,2].copy()
        axis/=np.linalg.norm(axis);x=np.cross([0,0,1],axis);x/=np.linalg.norm(x);level[:3,:3]=np.column_stack((x,np.cross(axis,x),axis))
        goal=server.solve_ik(stamped(level),q,'tool_axis');resolved=server.pose_from_joints(goal)
        path=server.plan_transit(q,goal,resolved,.2,.2,'cartesian');path=stopped_transit(path,server.limits)
        end=path.joint_trajectory.points[-1].positions
        validate_cartesian_shape(path,server.ik_solver,q,end)
        actual=server.ik_solver.evaluate(end)[0]
        if np.linalg.norm(actual[:3,3]-now[:3,3])>.001 or abs(actual[2,2])>.002:raise ValueError('Pickup leveling did not keep the tip fixed and pen horizontal')
        server.validate_states(sampled_positions(path));legs.append(('level pen at clearance',path))
    return legs

def rack_paths(server,start,top,bottom,settings):
    """Choose rack approach configuration against the full insertion, not a point."""
    from .paths import CartesianCurve,concatenate
    from .stroke_search import select_stroke
    from .job_planning import stamped
    curve=CartesianCurve([top,bottom]);deadline=time.monotonic()+180;rejected=[]
    def stopped():
        if time.monotonic()>deadline:raise RuntimeError('Pickup complete-insertion configuration search exceeded 180 seconds')
        if server.job_deadline is not None and time.monotonic()>server.job_deadline:raise RuntimeError('Complete job planning budget exceeded')
        return server.stop_requested or server.model_changed
    def valid(q):
        if stopped():raise RuntimeError('Pickup planning stopped')
        try:server.valid(q);return True
        except (RuntimeError,ValueError) as error:
            rejected[:]=[str(error)];return False
    def finish(distances,positions):
        q=list(positions[0]);preinsert=None;probe=None
        if settings['calibration_cycles']:
            target=bottom.copy();target[:3,3]-=bottom[:3,2]*settings['probe_span_m']
            server.planning_step('Checking complete pickup insertion and probe corridor')
            preinsert,_,_=server.trace_paths(q,[stamped(target)],'tool_axis','polyline',[False],settings['speed_m_s'],.003,.1,.1,False,True,0.)
            probe,_,_=server.trace_paths(preinsert.joint_trajectory.points[-1].positions,[stamped(bottom)],'tool_axis','polyline',[False],settings['probe_speed_m_s'],.003,.1,.1,False,True,0.)
            descent=concatenate([preinsert,probe])
        else:descent,_,_=server.trace_paths(q,[stamped(bottom)],'tool_axis','polyline',[False],settings['speed_m_s'],.003,.1,.1,False,True,0.)
        approach=server.plan_transit(start,q,server.pose_from_joints(q),.1,.1,'joint')
        if max(abs(a-b) for a,b in zip(approach.joint_trajectory.points[-1].positions,q))>1e-4:raise ValueError('Rack approach missed the selected insertion configuration')
        approach.joint_trajectory.points[-1].positions=list(q)
        approach=stopped_transit(approach,server.limits)
        server.validate_states(sampled_positions(approach),stopped)
        return dict(approach=approach,preinsert=preinsert,probe=probe,descent=descent)
    def progress(state):server.planning_step('Pickup: '+state['phase'],**{k:v for k,v in state.items() if k!='phase'})
    try:_,_,paths,selection=select_stroke(curve,'tool_axis',start,server.ik_solver,valid,stopped,finish,attempts=6,progress=progress)
    except RuntimeError as error:raise RuntimeError('Pickup complete insertion/approach: '+str(error)+(' Last state rejection: '+rejected[-1] if rejected else '')) from error
    paths['selection']=selection;return paths
