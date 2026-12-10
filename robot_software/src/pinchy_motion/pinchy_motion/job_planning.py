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
from .pickup import insertion_axis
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
    payload_context=None
    from .tool_payload import handling_mode,begin,end,mode as payload_mode,inventory_signature
    try:
        server.clear_path_preview();server.check_ready();server.plans.clear();server.stop_requested=False
        server.request_id=uuid.uuid4().hex;server.stage='planning job';server.job_state=None;(server.begin_planning('complete job') if hasattr(server,'begin_planning') else server.planning_progress.begin(server.request_id,'complete job'))
        if len(request.job_json.encode())>1_000_000:raise ValueError('Job exceeds 1 MB')
        job=normalize(json.loads(request.job_json),server.workspace);response.job_id=job['job_id']
        if job['steps'][0]['kind']=='pen_handling':payload_context=begin(handling_mode(server,job['steps'][0]['handling']))
        payload_inventory_signature=inventory_signature(server)
        from .rack_teaching import revision as rack_revision
        teaching_revision=rack_revision() if any(s['kind'] in ('pickup','pen_handling') for s in job['steps']) else None
        server.get_logger().info('JOB_EVENT '+json.dumps(dict(event='requested',request_id=server.request_id,job_id=job['job_id'],steps=len(job['steps']))))
        server.job_state=dict(job_id=job['job_id'],name=job['name'],state='planning',step_count=len(job['steps']),steps=[])
        revision=server.target_editor.revision;scene=server.scene_digest();model=server.model
        server.joint_validation_context=dict(request_id=server.request_id,model=model,scene=scene,checked=set())
        start=list(server.hold.applied if server.hardware else server.hold.commanded);q=list(start)
        server.valid(start);server.valid([server.actual[n] for n in JOINTS],measured=True)
        if max(abs(server.actual[n]-v) for n,v in zip(JOINTS,start))>.05:raise RuntimeError('Measured start differs from held command')
        legs=[];reports=[];all_targets=[];operations=[];qualifications=[];qualification_errors=[];handling_meta=None;offset=0.;deadline=time.monotonic()+900
        server.job_deadline=deadline
        def append_motion(trajectory,step,index,name=None,**extra):
            nonlocal q,offset
            trajectory=prepare_trajectory(trajectory,server.limits,rescale=False)
            gap=max(abs(a-b) for a,b in zip(q,trajectory.joint_trajectory.points[0].positions))
            if gap>1e-6:raise RuntimeError((name or step['name'])+f': job operation does not connect to preceding endpoint (maximum joint gap {gap:.8f} rad)')
            for endpoint in (trajectory.joint_trajectory.points[0],trajectory.joint_trajectory.points[-1]):
                if any(abs(v)>1e-7 for v in [*endpoint.velocities,*endpoint.accelerations]):raise RuntimeError((name or step['name'])+': separate operations require stopped smooth endpoint connections')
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
            if kind=='pen_handling':
                from .pen_handling import compile_step
                op,path,errors,handling_meta,description=compile_step(server,step['handling'],q)
                qualification_errors.extend(errors);summaries.append(description)
                if op['kind']=='motion':append_motion(path,step,index,description['title'],**{k:v for k,v in op.items() if k!='kind'})
                else:
                    append_action(step,index,op['kind'],seconds(path.joint_trajectory.points[-1]),**{k:v for k,v in op.items() if k!='kind'})
                all_targets.append(server.pose_from_joints(q))
            elif kind in ('grab','release'):
                append_action(step,index,'grabber',gripper_duration(kind),command=kind)
            elif kind=='wait':append_action(step,index,'wait',step['duration_s'],duration_s=step['duration_s'])
            elif kind=='pickup':
                d=step['pickup']
                if server.hardware:
                    try:qualifications.append(qualify_pickup(server.get_parameter('pickup_config').value,server.model,d,server.force_snapshot(required=d['stop_on_contact'])))
                    except ValueError as error:qualification_errors.append(str(error))
                if d['stop_on_contact']:server.force_snapshot(required=True)
                status=server.grabber_snapshot(required=True)
                if not status.get('grab_configured') or not status.get('release_configured'):raise ValueError('Pickup needs both grabber endpoints')
                top,bottom=pickup_poses(server.root,d);above,below=stamped(top),stamped(bottom)
                from .pickup_transit import stopped_transit,joint_line,staging
                if d['use_staging']:
                    from .rack_transfer import transfer_to_stage,rack_path
                    stage_q,_=staging(server,d)
                    path,source=transfer_to_stage(server,q,d);append_motion(path,step,index,step['name']+' move clear to rack')
                    approach,source=rack_path(server,q,top,d['holder'],'approach',d);summaries.append(dict(pickup_configuration_selection=dict(method='saved_joint_sequence',source=source)))
                else:
                    _,_,approach=server.route_to_pose(above,q,'tool_axis',.1,.1)
                    approach=stopped_transit(approach,server.limits)
                append_motion(approach,step,index,step['name']+' approach')
                append_action(step,index,'grabber',gripper_duration('release'),command='release')
                def insertion(target,speed):
                    if d['use_staging']:
                        from .rack_insertion import axial_path
                        return axial_path(server,q,target,d,server.last_rack_corridor,speed)
                    return server.trace_paths(q,[stamped(target)],'tool_axis','polyline',[False],speed,.003,.1,.1,False,True,0.)[0]
                if d['calibration_cycles']:
                    search=bottom.copy();search[:3,3]-=insertion_axis(top,bottom)*d['probe_span_m']
                    preinsert=insertion(search,d['speed_m_s'])
                    append_motion(preinsert,step,index,step['name']+' approach probe zone',abort_on_contact=True)
                    probe=insertion(bottom,d['probe_speed_m_s'])
                    descent=concatenate([preinsert,probe])
                    append_motion(probe,step,index,step['name']+' repeated seating probes',pickup_id=step['step_id'])
                    operations[-1].update(kind='pickup_probe',settings=d,descent_trajectory=descent)
                    # Preview the complete bounded corridor and repeat cycles; actual contact stops can occur earlier.
                    from .job_operations import reverse_trajectory
                    for _ in range(d['calibration_cycles']-1):
                        legs.extend([reverse_trajectory(probe),probe]);offset+=2*seconds(probe.joint_trajectory.points[-1])
                else:
                    descent=insertion(bottom,d['speed_m_s'])
                    append_motion(descent,step,index,step['name']+' straight insertion',pickup_id=step['step_id'],force_stop=d['stop_on_contact'],require_contact=d['require_contact'])
                append_action(step,index,'grabber',gripper_duration('grab'),command='grab')
                if d['post_grip_check']:
                    from .job_operations import reverse_trajectory
                    operations.append(dict(kind='pickup_verify',name=step['name']+' post-grip loading check',step_id=step['step_id'],step_index=index,pickup_id=step['step_id'],settings=d,trajectory=probe,descent_trajectory=descent))
                    legs.extend([reverse_trajectory(probe),probe]);offset+=2*seconds(probe.joint_trajectory.points[-1])
                from .job_operations import reverse_trajectory
                retract=reverse_trajectory(descent)
                append_motion(retract,step,index,step['name']+' straight extraction',pickup_id=step['step_id'],retract=True,descent_trajectory=descent)
                if d['use_staging']:append_motion(joint_line(server,q,stage_q),step,index,step['name']+' joint-line return to rack staging')
                for operation in operations[first_operation:]:operation['requires_sensor']=d['stop_on_contact']
                all_targets.extend([above,below,above])
            else:
                data=step['point_set'];targets=[]
                if server.hardware and any(p['contact'] for p in data['waypoints']):raise ValueError('Contact-tagged jobs remain mock-only until physical contact qualification')
                force_reference=None
                if step.get('pressure') in ('supervise','regulate'):
                    from pinchy_force.feedback import sensor_identity
                    force_reference=sensor_identity(server.force_snapshot(required=True))
                for p in data['waypoints']:
                    matrix=np.eye(4);matrix[:3,3]=p['xyz'];matrix[:3,:3]=Rotation.from_euler('xyz',p['rpy_deg'],degrees=True).as_matrix();targets.append(stamped(matrix))
                velocity=min(1.,math.radians(data['joint_speed_deg_s'])/max(v['velocity'] for v in server.limits.values()))
                acceleration=min(1.,math.radians(data['joint_acceleration_deg_s2'])/min(v['acceleration'] for v in server.limits.values()))
                args=(q,targets,data['orientation_mode'],data['style'],[p['contact'] for p in data['waypoints']],data['tcp_speed_m_s'],data['tcp_acceleration_m_s2'],velocity,acceleration,data['allow_contact_ramps'],data['enforce_tcp_speed'],data['tcp_min_speed_m_s'])
                tilt=data.get('drag_tilt_deg',0.)
                trajectory,summaries,resolved=(server.trace_with_approach if data['plan_pen_up_approach'] else server.trace_paths)(*args,**({'drag_tilt_deg':tilt} if tilt else {}))
                trajectory=prepare_trajectory(trajectory,server.limits,velocity,acceleration,rescale=False)
                endpoint=pose_matrix(targets[-1].pose)
                if tilt:
                    from .paths import CartesianCurve
                    curve=CartesianCurve([pose_matrix(p.pose) for p in targets],data['style'],tilt)
                    endpoint=curve.evaluate(curve.length,data['orientation_mode'])
                distance,angle=server.ik_solver.errors(trajectory.joint_trajectory.points[-1].positions,endpoint,data['orientation_mode'])
                if distance>.0002 or angle>.002:raise RuntimeError('Job step endpoint does not meet requested pose')
                if force_reference is not None and sensor_identity(server.force_snapshot(required=True))!=force_reference:raise RuntimeError('Force monitor/calibration changed during preview; replan')
                if step.get('pressure')=='regulate':
                    from .force_control import split_approach,build_envelope
                    if len(summaries)!=1:raise ValueError('Automatic pressure requires one complete stroke')
                    approach,stroke=split_approach(trajectory,summaries[0]);envelope=build_envelope(server,stroke,velocity,acceleration,summaries[0],data.get('pressure_surface'))
                    # Touch is judged from free air, so a spring block stuck pressed would read as touching:
                    # the pen's in-air reading is checked before the approach (force_control.check_in_air).
                    append_motion(approach,step,index,step['name']+' pen-up contact approach',**({} if data.get('pressure_hold')=='fixed' else {'air_check':True}))
                    if data.get('pressure_hold')=='fixed':
                        # No pressure control: preview keeps the nominal stroke; execution runs the fixed-depth
                        # branch from the checked grid, with the sensor only as an overload stop.
                        from .force_control import fixed_depth_trajectory,FIXED_PRESS_M
                        press=data.get('pressure_press_m');press=FIXED_PRESS_M if press is None else press
                        append_motion(stroke,step,index,pressure='supervise',fixed_depth=fixed_depth_trajectory(server,stroke,envelope,press),force_reference=envelope['identity'])
                    else:
                        envelope['hold']=data.get('pressure_hold','band')
                        if data.get('pressure_press_m') is not None:envelope['press_m']=data['pressure_press_m']
                        append_motion(stroke,step,index,pressure='regulate',force_envelope=envelope,force_reference=envelope['identity'])
                else:append_motion(trajectory,step,index,pressure=step.get('pressure','monitor'),**({'force_reference':force_reference} if force_reference is not None else {}))
                all_targets.extend(resolved if tilt else targets)
            reports.append(dict(step_id=step['step_id'],name=step['name'],kind=kind,start_s=begin,end_s=offset,timing=summaries,operation_start=first_operation,operation_count=len(operations)-first_operation))
            if sum(len(t.joint_trajectory.points) for t in legs)-(len(legs)-1)>12000 or offset>300:raise ValueError('Complete-job preview limit is 12000 aggregate samples / 300 seconds; each motion remains limited to 3000 samples / 120 seconds. Split the job or reduce probe repetitions')
        server.planning_step('Checking complete job bounds and connections')
        # This aggregate is a display/validation record, never one dispatched
        # controller goal. Every actual motion was checked at the 3000-point cap.
        trajectory=prepare_trajectory(concatenate(legs),server.limits,rescale=False,max_points=12000,max_duration=300.)
        # An exact joint trajectory checked by the helper during THIS preview
        # needs no second identical collision pass. No verdict is persisted or
        # shared with another plan; fresh model/scene/start checks still follow.
        already_checked=server.validation_digest(trajectory,scene) in server.joint_validation_context['checked']
        if not already_checked:server.validate_states(sampled_positions(trajectory),lambda:server.stop_requested or server.model_changed or time.monotonic()>deadline)
        server.check_ready()
        if server.stop_requested or server.model_changed or server.model!=model or server.scene_digest()!=scene or server.target_editor.revision!=revision:raise RuntimeError('Job scene/model/target changed or planning stopped; no plan retained')
        if teaching_revision is not None and teaching_revision!=rack_revision():raise RuntimeError('Rack teaching changed during planning; plan again')
        held=server.hold.applied if server.hardware else server.hold.commanded
        if max(abs(a-b) for a,b in zip(start,held))>.01 or max(abs(server.actual[n]-v) for n,v in zip(JOINTS,start))>.05:raise RuntimeError('Job start moved while planning')
        final=server.pose_from_joints(q);req=GetPositionFK.Request();req.header.frame_id='base_link';req.fk_link_names=['pointer_tip'];req.robot_state=server.robot_state(q)
        native=server.call(server.fk,req)
        if native.error_code.val!=1:raise RuntimeError('MoveIt job endpoint FK unavailable')
        distance,angle=pose_error(final.pose,native.pose_stamped[0].pose)
        if distance>1e-6 or angle>1e-5:raise RuntimeError('Live and MoveIt job endpoint models disagree')
        if qualification_errors:
            for report in reports:report['execution_qualified']=False
        token=uuid.uuid4().hex
        server.plans[token]=dict(trajectory=trajectory,start=start,target=final,requested_target=all_targets[-1] if all_targets else final,model=model,scene=scene,target_revision=revision,
            created=time.monotonic(),orientation_mode='tool_axis',path_mode='job',expires_after=180.,validation_digest=server.validation_digest(trajectory,scene),job=job,job_steps=reports,
            operations=operations,operation_digest=operation_digest(operations),pickup_qualification=qualifications,pickup_qualification_pending=bool(qualification_errors),rack_teaching_revision=teaching_revision)
        if handling_meta:server.plans[token].update(pen_handling=handling_meta,payload_mode=payload_mode(server),payload_inventory_signature=payload_inventory_signature)
        # An unqualified physical preview has NO executable server token, including
        # when this lazy planner module is loaded by an older running gateway.
        if qualification_errors:server.plans.pop(token,None)
        executable_token='' if qualification_errors else token
        server.active_id=executable_token;server.stage='job preview only' if qualification_errors else 'job planned';server.job_state.update(state='preview_only' if qualification_errors else 'preview',plan_id=executable_token,steps=reports,duration_s=offset,operation_count=len(operations))
        server.preview.publish(DisplayTrajectory(model_id=server.root.get('name'),trajectory_start=server.robot_state(start),trajectory=[trajectory]))
        if all_targets:server.show_path_preview(trajectory,all_targets)
        response.success=True;response.plan_id=executable_token;response.duration=offset;response.trajectory=trajectory;response.steps_report_json=json.dumps(reports)
        response.message=('Geometry preview ready' if qualification_errors else 'Complete run ready')+f': {len(reports)} steps / {len(operations)} ordered operations, estimated {offset:.2f} seconds. Each stroke executes continuously; gripper/wait/pickup operations execute in order. No motion sent.'
        if handling_meta:
            description=reports[0]['timing'][0]
            response.message=f"Step {handling_meta['index']+1}/{description['total_steps']}: {description['title']}. {description['detail']} No commands sent by planning."
            response.message+=' Collision tool: '+payload_mode(server)+'.'
            if handling_meta.get('transfer_source'):response.message+=' '+handling_meta['transfer_source']+'.'
            if handling_meta.get('contact_calibration_note'):response.message+=' Attended execution enabled; contact calibration unverified.'
            if handling_meta.get('no_motion_needed'):response.message+=' Already at this step’s pose; execution only acknowledges a short hold.'
        if qualification_errors:response.message+=' PREVIEW ONLY — physical pickup execution is blocked: '+'; '.join(sorted(set(qualification_errors)))
        if not handling_meta:
            reserve=trajectory_reserve(trajectory,server.limits);response.message+=f" Minimum modeled joint reserve: {reserve['joint']} {reserve['margin_deg']:.2f}°. Physical contact remains unqualified."
        server.get_logger().info('JOB_EVENT '+json.dumps(dict(event='planned',request_id=server.request_id,job_id=job['job_id'],plan_id=token,duration_s=offset,steps=reports)))
    except Exception as error:
        server.plans.clear();server.stage='job rejected';response.message=str(error)
        if server.job_state is not None:server.job_state.update(state='rejected',error=str(error))
        server.get_logger().warn('Job rejected: '+str(error));server.get_logger().info('JOB_EVENT '+json.dumps(dict(event='rejected',request_id=server.request_id,message=str(error))))
    finally:
        if payload_context is not None:end(payload_context)
        server.job_deadline=None;server.joint_validation_context=None
        server.end_planning() if hasattr(server,'end_planning') else server.planning_progress.end()  # end_planning also logs phase timing
        server.operation.release()
    return response
