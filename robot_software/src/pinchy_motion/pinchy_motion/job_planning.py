"""Whole local-job preview using the existing MotionServer planner and gateway."""
import json,math,time,uuid
import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped,Quaternion
from moveit_msgs.msg import DisplayTrajectory
from moveit_msgs.srv import GetPositionFK
from pinchy_bringup.control_contract import JOINTS
from .job_files import normalize
from .paths import concatenate,pose_matrix
from .geometry import prepare_trajectory,sampled_positions,seconds,pose_error,trajectory_reserve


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
        legs=[];reports=[];all_targets=[];offset=0.;deadline=time.monotonic()+900
        server.job_deadline=deadline
        for index,step in enumerate(job['steps']):
            if server.stop_requested or server.model_changed or time.monotonic()>deadline:raise RuntimeError('Job planning stopped, model changed or 900-second budget exceeded; no partial plan retained')
            data=step['point_set'];targets=[]
            if server.hardware and any(p['contact'] for p in data['waypoints']):raise ValueError('Contact-tagged jobs remain mock-only until physical contact qualification')
            for p in data['waypoints']:
                target=PoseStamped();target.header.frame_id='base_link';target.pose.position.x,target.pose.position.y,target.pose.position.z=p['xyz']
                r=Rotation.from_euler('xyz',p['rpy_deg'],degrees=True).as_quat();target.pose.orientation=Quaternion(x=float(r[0]),y=float(r[1]),z=float(r[2]),w=float(r[3]));targets.append(target)
            velocity=min(1.,math.radians(data['joint_speed_deg_s'])/max(v['velocity'] for v in server.limits.values()))
            acceleration=min(1.,math.radians(data['joint_acceleration_deg_s2'])/min(v['acceleration'] for v in server.limits.values()))
            server.job_state.update(step_index=index,step_name=step['name'])
            server.planning_step('Planning complete job step',job_step=index+1,job_steps=len(job['steps']),job_step_name=step['name'])
            args=(q,targets,data['orientation_mode'],data['style'],[p['contact'] for p in data['waypoints']],data['tcp_speed_m_s'],data['tcp_acceleration_m_s2'],velocity,acceleration,data['allow_contact_ramps'],data['enforce_tcp_speed'],data['tcp_min_speed_m_s'])
            trajectory,summaries,_=(server.trace_with_approach if data['plan_pen_up_approach'] else server.trace_paths)(*args)
            trajectory=prepare_trajectory(trajectory,server.limits,velocity,acceleration,rescale=False)
            if max(abs(a-b) for a,b in zip(q,trajectory.joint_trajectory.points[0].positions))>1e-6:raise RuntimeError('Job step does not connect to the preceding endpoint')
            for endpoint in (trajectory.joint_trajectory.points[0],trajectory.joint_trajectory.points[-1]):
                if any(abs(v)>1e-7 for v in [*endpoint.velocities,*endpoint.accelerations]):raise RuntimeError('Separate job steps require stopped, smooth endpoint connections')
            end=server.pose_from_joints(trajectory.joint_trajectory.points[-1].positions)
            distance,angle=server.ik_solver.errors(trajectory.joint_trajectory.points[-1].positions,pose_matrix(targets[-1].pose),data['orientation_mode'])
            if distance>.0002 or angle>.002:raise RuntimeError('Job step endpoint does not meet its requested pose')
            duration=seconds(trajectory.joint_trajectory.points[-1]);reports.append(dict(step_id=step['step_id'],name=step['name'],kind=step['kind'],start_s=offset,end_s=offset+duration,timing=summaries))
            offset+=duration;legs.append(trajectory);q=list(trajectory.joint_trajectory.points[-1].positions);all_targets.extend(targets)
            if sum(len(t.joint_trajectory.points) for t in legs)-(len(legs)-1)>3000 or offset>120:raise ValueError('Initial job limit is 3000 trajectory samples / 120 seconds; split the job')
        server.planning_step('Checking complete job bounds and connections')
        trajectory=prepare_trajectory(concatenate(legs),server.limits,rescale=False)
        if len(trajectory.joint_trajectory.points)>3000 or seconds(trajectory.joint_trajectory.points[-1])>120:raise ValueError('Job exceeds controller preview budget')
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
        server.plans[token]=dict(trajectory=trajectory,start=start,target=final,requested_target=all_targets[-1],model=model,scene=scene,target_revision=revision,
            created=time.monotonic(),orientation_mode=job['steps'][-1]['point_set']['orientation_mode'],path_mode='job',expires_after=180.,validation_digest=server.validation_digest(trajectory,scene),job=job,job_steps=reports)
        server.active_id=token;server.stage='job planned';server.job_state.update(state='preview',plan_id=token,steps=reports,duration_s=offset)
        server.preview.publish(DisplayTrajectory(model_id=server.root.get('name'),trajectory_start=server.robot_state(start),trajectory=[trajectory]));server.show_path_preview(trajectory,all_targets)
        response.success=True;response.plan_id=token;response.duration=offset;response.trajectory=trajectory;response.steps_report_json=json.dumps(reports)
        response.message=f'Complete job ready: {len(reports)} steps, {offset:.2f} seconds. No motion sent. All steps checked; Execute uses one shared controller trajectory.'
        reserve=trajectory_reserve(trajectory,server.limits)
        response.message+=f" Minimum modeled joint reserve: {reserve['joint']} {reserve['margin_deg']:.2f}°; physical accuracy/contact remain unqualified."
        server.get_logger().info('JOB_EVENT '+json.dumps(dict(event='planned',request_id=server.request_id,job_id=job['job_id'],plan_id=token,duration_s=offset,steps=reports)))
    except Exception as error:
        server.plans.clear();server.stage='job rejected';response.message=str(error)
        if server.job_state is not None:server.job_state.update(state='rejected',error=str(error))
        server.get_logger().warn('Job rejected: '+str(error))
        server.get_logger().info('JOB_EVENT '+json.dumps(dict(event='rejected',request_id=server.request_id,message=str(error))))
    finally:
        server.job_deadline=None;server.planning_progress.end();server.operation.release()
    return response
