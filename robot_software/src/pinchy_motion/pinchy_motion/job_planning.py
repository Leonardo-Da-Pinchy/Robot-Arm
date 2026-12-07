"""Atomic preview of ordered run operations through the shared motion gateway."""
import copy,hashlib,json,math,time,uuid
import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped,Quaternion
from moveit_msgs.msg import DisplayTrajectory,RobotTrajectory
from moveit_msgs.srv import GetPositionFK
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from pinchy_bringup.control_contract import JOINTS
from .job_files import normalize
from .pickup import poses as pickup_poses,qualified as qualify_pickup
from .paths import concatenate,pose_matrix
from .geometry import prepare_trajectory,sampled_positions,seconds,pose_error,trajectory_reserve


def stamped(matrix):
    p=PoseStamped();p.header.frame_id='base_link';p.pose.position.x,p.pose.position.y,p.pose.position.z=map(float,matrix[:3,3])
    q=Rotation.from_matrix(matrix[:3,:3]).as_quat();p.pose.orientation=Quaternion(x=float(q[0]),y=float(q[1]),z=float(q[2]),w=float(q[3]));return p


def stationary(q,duration):
    t=RobotTrajectory();t.joint_trajectory.joint_names=list(JOINTS)
    for sec in [0.,max(.01,duration)]:t.joint_trajectory.points.append(JointTrajectoryPoint(positions=list(q),velocities=[0.]*6,accelerations=[0.]*6,time_from_start=Duration(sec=int(sec),nanosec=int((sec%1)*1e9))))
    return t


def operation_digest(operations):
    from rosidl_runtime_py.convert import message_to_ordereddict
    def serial(value):
        if hasattr(value,'get_fields_and_field_types'):return message_to_ordereddict(value)
        raise TypeError(type(value).__name__)
    return hashlib.sha256(json.dumps(operations,default=serial,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def plan_job(server,request,response):
    if not server.operation.acquire(False):response.message='Another operation is active';return response
    try:
        server.clear_path_preview();server.check_ready();server.plans.clear();server.stop_requested=False
        server.request_id=uuid.uuid4().hex;server.stage='planning job';server.job_state=None;server.planning_progress.begin(server.request_id,'complete job')
        if len(request.job_json.encode())>1_000_000:raise ValueError('Job exceeds 1 MB')
        job=normalize(json.loads(request.job_json),server.workspace);response.job_id=job['job_id']
        server.get_logger().info('JOB_EVENT '+json.dumps(dict(event='requested',request_id=server.request_id,job_id=job['job_id'],steps=len(job['steps']))))
        server.job_state=dict(job_id=job['job_id'],name=job['name'],state='planning',step_count=len(job['steps']),steps=[])
        revision=server.target_editor.revision;scene=server.scene_digest();model=server.model
        start=list(server.hold.applied if server.hardware else server.hold.commanded);q=list(start)
        server.valid(start);server.valid([server.actual[n] for n in JOINTS],measured=True)
        if max(abs(server.actual[n]-v) for n,v in zip(JOINTS,start))>.05:raise RuntimeError('Measured start differs from held command')
        legs=[];reports=[];all_targets=[];operations=[];offset=0.;deadline=time.monotonic()+900
        server.job_deadline=deadline
        def append_motion(trajectory,step,index,name=None,**extra):
            nonlocal q,offset
            trajectory=prepare_trajectory(trajectory,server.limits,rescale=False)
            if max(abs(a-b) for a,b in zip(q,trajectory.joint_trajectory.points[0].positions))>1e-6:raise RuntimeError('Job operation does not connect to preceding endpoint')
            for endpoint in (trajectory.joint_trajectory.points[0],trajectory.joint_trajectory.points[-1]):
                if any(abs(v)>1e-7 for v in [*endpoint.velocities,*endpoint.accelerations]):raise RuntimeError('Separate operations require stopped smooth endpoint connections')
            operations.append(dict(kind='motion',name=name or step['name'],step_id=step['step_id'],step_index=index,trajectory=trajectory,**extra))
            legs.append(trajectory);q=list(trajectory.joint_trajectory.points[-1].positions);offset+=seconds(trajectory.joint_trajectory.points[-1])
        def append_action(step,index,kind,duration,**extra):
            nonlocal offset
            operations.append(dict(kind=kind,name=step['name']+' '+extra.get('command',kind),step_id=step['step_id'],step_index=index,**extra))
            legs.append(stationary(q,duration));offset+=max(.01,duration)
        def gripper_duration(command):
            status=server.grabber_snapshot(required=True)
            if not status.get(command+'_configured'):raise ValueError('Grabber endpoint is not configured: '+command)
            return (status.get('grab_pwm_seconds') or 0.)+2. if command=='grab' else 2.
        for index,step in enumerate(job['steps']):
            if server.stop_requested or server.model_changed or time.monotonic()>deadline:raise RuntimeError('Job planning stopped, model changed or 900-second budget exceeded; no partial plan retained')
            begin=offset;summaries=[];first_operation=len(operations)
            server.job_state.update(step_index=index,step_name=step['name']);server.planning_step('Planning complete job step',job_step=index+1,job_steps=len(job['steps']),job_step_name=step['name'])
            kind=step['kind']
            if kind in ('grab','release'):
                append_action(step,index,'grabber',gripper_duration(kind),command=kind)
            elif kind=='wait':append_action(step,index,'wait',step['duration_s'],duration_s=step['duration_s'])
            elif kind=='pickup':
                d=step['pickup']
                if server.hardware:qualify_pickup(server.get_parameter('pickup_config').value,server.model,d,server.force_snapshot(required=d['stop_on_contact']))
                if d['stop_on_contact']:server.force_snapshot(required=True)
                status=server.grabber_snapshot(required=True)
                if not status.get('grab_configured') or not status.get('release_configured'):raise ValueError('Pickup needs both grabber endpoints')
                top,bottom=pickup_poses(server.root,d);above,below=stamped(top),stamped(bottom)
                _,_,approach=server.route_to_pose(above,q,'tool_axis',.1,.1)
                approach=prepare_trajectory(approach,server.limits,.1,.1)
                append_motion(approach,step,index,step['name']+' approach')
                append_action(step,index,'grabber',gripper_duration('release'),command='release')
                descent,_,_=server.trace_paths(q,[below],'tool_axis','polyline',[False],d['speed_m_s'],.003,.1,.1,False,True,0.)
                append_motion(descent,step,index,step['name']+' straight insertion',pickup_id=step['step_id'],force_stop=d['stop_on_contact'],require_contact=d['require_contact'])
                append_action(step,index,'grabber',gripper_duration('grab'),command='grab')
                from .job_operations import reverse_trajectory
                retract=reverse_trajectory(descent)
                append_motion(retract,step,index,step['name']+' straight extraction',pickup_id=step['step_id'],retract=True,descent_trajectory=descent)
                for operation in operations[first_operation:]:operation['requires_sensor']=d['stop_on_contact']
                all_targets.extend([above,below,above])
            else:
                data=step['point_set'];targets=[]
                if server.hardware and any(p['contact'] for p in data['waypoints']):raise ValueError('Contact-tagged jobs remain mock-only until physical contact qualification')
                if step.get('pressure')=='supervise':server.force_snapshot(required=True)
                for p in data['waypoints']:
                    matrix=np.eye(4);matrix[:3,3]=p['xyz'];matrix[:3,:3]=Rotation.from_euler('xyz',p['rpy_deg'],degrees=True).as_matrix();targets.append(stamped(matrix))
                velocity=min(1.,math.radians(data['joint_speed_deg_s'])/max(v['velocity'] for v in server.limits.values()))
                acceleration=min(1.,math.radians(data['joint_acceleration_deg_s2'])/min(v['acceleration'] for v in server.limits.values()))
                args=(q,targets,data['orientation_mode'],data['style'],[p['contact'] for p in data['waypoints']],data['tcp_speed_m_s'],data['tcp_acceleration_m_s2'],velocity,acceleration,data['allow_contact_ramps'],data['enforce_tcp_speed'],data['tcp_min_speed_m_s'])
                trajectory,summaries,_=(server.trace_with_approach if data['plan_pen_up_approach'] else server.trace_paths)(*args)
                trajectory=prepare_trajectory(trajectory,server.limits,velocity,acceleration,rescale=False)
                distance,angle=server.ik_solver.errors(trajectory.joint_trajectory.points[-1].positions,pose_matrix(targets[-1].pose),data['orientation_mode'])
                if distance>.0002 or angle>.002:raise RuntimeError('Job step endpoint does not meet requested pose')
                append_motion(trajectory,step,index,pressure=step.get('pressure','monitor'));all_targets.extend(targets)
            reports.append(dict(step_id=step['step_id'],name=step['name'],kind=kind,start_s=begin,end_s=offset,timing=summaries,operation_start=first_operation,operation_count=len(operations)-first_operation))
            if sum(len(t.joint_trajectory.points) for t in legs)-(len(legs)-1)>3000 or offset>120:raise ValueError('Initial job limit is 3000 trajectory samples / 120 seconds; split the job')
        server.planning_step('Checking complete job bounds and connections')
        trajectory=prepare_trajectory(concatenate(legs),server.limits,rescale=False)
        server.validate_states(sampled_positions(trajectory),lambda:server.stop_requested or server.model_changed or time.monotonic()>deadline)
        server.check_ready()
        if server.stop_requested or server.model_changed or server.model!=model or server.scene_digest()!=scene or server.target_editor.revision!=revision:raise RuntimeError('Job scene/model/target changed or planning stopped; no plan retained')
        held=server.hold.applied if server.hardware else server.hold.commanded
        if max(abs(a-b) for a,b in zip(start,held))>.01 or max(abs(server.actual[n]-v) for n,v in zip(JOINTS,start))>.05:raise RuntimeError('Job start moved while planning')
        final=server.pose_from_joints(q);req=GetPositionFK.Request();req.header.frame_id='base_link';req.fk_link_names=['pointer_tip'];req.robot_state=server.robot_state(q)
        native=server.call(server.fk,req)
        if native.error_code.val!=1:raise RuntimeError('MoveIt job endpoint FK unavailable')
        distance,angle=pose_error(final.pose,native.pose_stamped[0].pose)
        if distance>1e-6 or angle>1e-5:raise RuntimeError('Live and MoveIt job endpoint models disagree')
        token=uuid.uuid4().hex
        server.plans[token]=dict(trajectory=trajectory,start=start,target=final,requested_target=all_targets[-1] if all_targets else final,model=model,scene=scene,target_revision=revision,
            created=time.monotonic(),orientation_mode='tool_axis',path_mode='job',expires_after=180.,validation_digest=server.validation_digest(trajectory,scene),job=job,job_steps=reports,
            operations=operations,operation_digest=operation_digest(operations),pickup_qualification=([qualify_pickup(server.get_parameter('pickup_config').value,model,s['pickup'],server.force_snapshot(required=s['pickup']['stop_on_contact'])) for s in job['steps'] if s['kind']=='pickup'] if server.hardware else []))
        server.active_id=token;server.stage='job planned';server.job_state.update(state='preview',plan_id=token,steps=reports,duration_s=offset,operation_count=len(operations))
        server.preview.publish(DisplayTrajectory(model_id=server.root.get('name'),trajectory_start=server.robot_state(start),trajectory=[trajectory]))
        if all_targets:server.show_path_preview(trajectory,all_targets)
        response.success=True;response.plan_id=token;response.duration=offset;response.trajectory=trajectory;response.steps_report_json=json.dumps(reports)
        response.message=f'Complete run ready: {len(reports)} steps / {len(operations)} ordered operations, estimated {offset:.2f} seconds. Each stroke executes continuously; gripper/wait/pickup operations execute in order. No motion sent.'
        reserve=trajectory_reserve(trajectory,server.limits);response.message+=f" Minimum modeled joint reserve: {reserve['joint']} {reserve['margin_deg']:.2f}°. Physical contact remains unqualified."
        server.get_logger().info('JOB_EVENT '+json.dumps(dict(event='planned',request_id=server.request_id,job_id=job['job_id'],plan_id=token,duration_s=offset,steps=reports)))
    except Exception as error:
        server.plans.clear();server.stage='job rejected';response.message=str(error)
        if server.job_state is not None:server.job_state.update(state='rejected',error=str(error))
        server.get_logger().warn('Job rejected: '+str(error));server.get_logger().info('JOB_EVENT '+json.dumps(dict(event='rejected',request_id=server.request_id,message=str(error))))
    finally:server.job_deadline=None;server.planning_progress.end();server.operation.release()
    return response
