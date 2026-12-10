"""Ordered job execution on one existing controller and one existing PWM server.

No action is sent until whole-job preview succeeds. Each stroke is one action;
non-motion operations remain explicit. No action replay after failure.
"""
import copy,time,threading,json,math
import numpy as np
from control_msgs.action import FollowJointTrajectory
from pinchy_motion_interfaces.srv import GrabberCommand
from pinchy_motion_interfaces.action import ExecutePlan
from pinchy_bringup.control_contract import JOINTS
from .geometry import seconds,prepare_trajectory
from .paths import concatenate


GRIP_CLEAR_V=.06  # sensor counts as unloaded within 0.06 V of its 3.43 V reference (3.41 V typical)


def guard(server,handle,record,required_sensor=False):
    from .rack_teaching import check_revision
    check_revision(record)
    if handle.is_cancel_requested or server.stop_requested:raise RuntimeError('Job stopped; remaining operations discarded')
    server.check_ready()
    if server.model_changed or server.model!=record['model'] or server.target_editor.revision!=record['target_revision']:raise RuntimeError('Job model/target changed')
    if record.get('pen_handling'):
        from .pen_handling import validate_execution_order_only
        validate_execution_order_only(server,record['pen_handling'])
    if required_sensor or record.get('force_reference'):
        sample=server.force_snapshot(required=True)
        if record.get('force_reference'):
            from pinchy_force.feedback import sensor_identity
            if sensor_identity(sample)!=record['force_reference']:raise RuntimeError('Force monitor/calibration changed since preview; stop and replan')
        if sample.get('state')=='overload':raise RuntimeError('Pressure overload; remaining job discarded')


def awaited(server,future,handle,record,timeout=5,required_sensor=False):
    deadline=time.monotonic()+timeout
    while not future.done():
        guard(server,handle,record,required_sensor)
        if time.monotonic()>deadline:raise RuntimeError('Job service/controller response timed out')
        time.sleep(.01)
    return future.result()


def reverse_trajectory(trajectory):
    """Exact time reversal retains the selected continuous joint branch."""
    from builtin_interfaces.msg import Duration
    result=copy.deepcopy(trajectory);duration=seconds(trajectory.joint_trajectory.points[-1])
    result.joint_trajectory.points=list(reversed(result.joint_trajectory.points))
    for point in result.joint_trajectory.points:
        ns=round((duration-seconds(point))*1e9);point.time_from_start=Duration(sec=ns//10**9,nanosec=ns%10**9)
        point.velocities=[-v for v in point.velocities]
    return result


def reverse_prefix(server,trajectory,held,speed=.001):
    """Retrace only the verified insertion prefix, starting at acknowledged hold.

    A contact-stop branch changes joint location. It never dispatches the old
    bottom-to-top path from a mismatching start. The actual held state is checked
    on the same straight insertion line, then the reverse is freshly timed/checked.
    """
    original=trajectory.joint_trajectory.points
    line=np.array([p.positions for p in original]);held=np.asarray(held)
    # Select by TCP progress, not nearest-joint distance across another branch.
    start=server.ik_solver.evaluate(line[0])[0];end=server.ik_solver.evaluate(line[-1])[0];now=server.ik_solver.evaluate(held)[0]
    delta=end[:3,3]-start[:3,3];length=np.linalg.norm(delta)
    if length<1e-9:raise RuntimeError('Insertion has no retractable length')
    axis=delta/length
    progress=float((now[:3,3]-start[:3,3])@axis)
    if not -.0002<=progress<=length+.0002 or np.linalg.norm(now[:3,3]-start[:3,3]-progress*axis)>.0002:raise RuntimeError('Contact stop is outside the verified insertion line; pickup aborted')
    if np.linalg.norm(now[:3,2]-start[:3,2])>.002:raise RuntimeError('Contact stop orientation changed; pickup aborted')
    # Recompute a slow straight Cartesian trace from acknowledged feedback.
    target=server.pose_from_joints(original[0].positions)
    result,_,_=server.trace_paths(list(held),[target],'full','polyline',[False],speed,.003,.1,.1,False,True,0.)
    if max(abs(a-b) for a,b in zip(result.joint_trajectory.points[-1].positions,original[0].positions))>.001:raise RuntimeError('Contact extraction did not return to the previewed approach configuration')
    server.validate_states([p.positions for p in result.joint_trajectory.points])
    return result


def run_motion(server,handle,record,op):
    if op.get('force_reference'):record=dict(record,force_reference=op['force_reference'])
    guard(server,handle,record,op.get('requires_sensor',False) or op.get('force_stop',False) or op.get('pressure')=='supervise')
    event_kind=op.get('sensor_event','contact' if op.get('force_stop') else None)
    if (event_kind=='contact' or op.get('abort_on_contact')) and server.force_snapshot(required=True).get('contact'):raise RuntimeError('Sensor is already loaded before insertion; no pickup descent sent')
    trajectory=op['trajectory'];points=trajectory.joint_trajectory.points
    held=server.hold.applied if server.hardware else server.hold.commanded
    if max(abs(a-b) for a,b in zip(held,points[0].positions))>.01:raise RuntimeError('Operation start moved; replan complete job')
    goal=FollowJointTrajectory.Goal(trajectory=copy.deepcopy(trajectory.joint_trajectory))
    goal.trajectory.header.stamp.sec=0;goal.trajectory.header.stamp.nanosec=0
    server.goal_dispatched=True
    server.controller_goal=awaited(server,server.controller.send_goal_async(goal),handle,record,required_sensor=op.get('requires_sensor',False) or op.get('force_stop',False) or op.get('pressure')=='supervise')
    if not server.controller_goal.accepted:raise RuntimeError('Controller rejected job operation')
    result=server.controller_goal.get_result_async();began=time.monotonic();duration=seconds(points[-1]);scene_at=began
    while not result.done():
        guard(server,handle,record,op.get('requires_sensor',False) or op.get('pressure')=='supervise')
        sample=server.force_snapshot(required=op.get('requires_sensor',False) or op.get('force_stop',False) or op.get('pressure')=='supervise')
        if sample and sample.get('valid'):
            if (op.get('force_stop') or op.get('pressure')=='supervise') and sample.get('state')=='overload':raise RuntimeError('Pressure overload; remaining job discarded')
            if op.get('abort_on_contact') and sample.get('contact'):raise RuntimeError('Contact occurred before the bounded probe corridor; pickup stopped')
            if (event_kind=='contact' and sample.get('contact')) or (event_kind=='release' and not sample.get('contact')):
                # Internal contact hold must not clear an external Stop/cancel.
                future=server.hold.request();event=threading.Event();future.add_done_callback(lambda _:event.set())
                if not event.wait(9):raise RuntimeError('Contact stop hold timed out')
                ok,message=future.result()
                if not ok:raise RuntimeError('Contact stop hold failed: '+message)
                guard(server,handle,record,True)
                held=list(server.hold.applied if server.hardware else server.hold.commanded)
                server.valid(held)
                return dict(contact=event_kind=='contact',released=event_kind=='release',held=held,sensor_sample=copy.deepcopy(sample))
        if time.monotonic()-began>duration+5:raise RuntimeError('Job operation execution timed out')
        if time.monotonic()-scene_at>.5:
            if server.scene_digest()!=record['scene']:raise RuntimeError('Planning scene changed during job')
            scene_at=time.monotonic()
        handle.publish_feedback(ExecutePlan.Feedback(stage=op['name'],progress=float(min(.99,(op['index']+min(1.,(time.monotonic()-began)/max(duration,.01)))/len(record['operations'])))))
        time.sleep(.02)
    outcome=result.result()
    if outcome.status!=4 or outcome.result.error_code!=0:raise RuntimeError('Controller stopped: '+outcome.result.error_string)
    guard(server,handle,record)
    if op.get('abort_on_contact') and server.force_snapshot(required=True).get('contact'):raise RuntimeError('Early pickup contact; no grip sent')
    if event_kind:
        sample=server.force_snapshot(required=True)
        if sample.get('state')=='overload':raise RuntimeError('Pressure overload at insertion endpoint')
        if event_kind=='release' and sample.get('contact'):raise RuntimeError('Contact did not clear within bounded backoff; no further pickup motion sent')
        if op.get('require_contact') and not sample.get('contact'):raise RuntimeError('Insertion height reached without required seating contact; no grip sent')
        return dict(contact=sample.get('contact',False),released=not sample.get('contact',False),held=list(points[-1].positions),sensor_sample=copy.deepcopy(sample))
    return None


def run_operations(server,handle,record):
    contact_branches={}
    for index,original in enumerate(record['operations']):
        guard(server,handle,record)
        if server.scene_digest()!=record['scene']:raise RuntimeError('Planning scene changed between operations')
        op=dict(original,index=index);guard(server,handle,record,op.get('requires_sensor',False));server.stage=op['name']
        server.job_state.update(state='executing',operation_index=index,operation_count=len(record['operations']),step_index=op['step_index'],step_name=op['name'],progress=index/len(record['operations']))
        server.get_logger().info('JOB_EVENT '+json.dumps(dict(event='operation_started',job_id=record['job']['job_id'],index=index,step_id=op['step_id'],kind=op['kind'],name=op['name'])))
        if op['kind'] in ('pickup_probe','pickup_verify'):
            from .pickup_calibration import calibrate_probe,verify_grip
            key=op['pickup_id']
            branch=(calibrate_probe(server,handle,record,op) if op['kind']=='pickup_probe' else verify_grip(server,handle,record,op,contact_branches[key]))
            branch['retract_trajectory']=reverse_prefix(server,op['descent_trajectory'],branch['held'],op['settings']['speed_m_s'])
            contact_branches[key]=branch
        elif op['kind']=='motion':
            if op.get('air_check'):
                from .force_control import check_in_air
                check_in_air(server)
            if op.get('baseline_before'):
                from .pickup_calibration import sample_baseline
                record['pen_sensor_baseline']=sample_baseline(server,handle,record)
            key=op.get('pickup_id')
            if op.get('retract') and key in contact_branches:
                op['trajectory']=contact_branches[key]['retract_trajectory']
            if op.get('force_envelope'):
                from .force_control import execute_force
                result=execute_force(server,handle,record,op['force_envelope'],op['trajectory'])
            elif op.get('fixed_depth') is not None:result=run_motion(server,handle,record,dict(op,trajectory=op['fixed_depth']))
            else:result=run_motion(server,handle,record,op)
            if record.get('pen_handling') and result is not None:record['pen_sensor_event']=copy.deepcopy(result)
            if op.get('baseline_after'):
                from .pickup_calibration import sample_baseline
                record['pen_sensor_baseline']=sample_baseline(server,handle,record)
            if op.get('retract') and key in contact_branches and contact_branches[key].get('report'):
                from .pickup_calibration import sample_baseline,save_report
                report=contact_branches[key]['report'];report['baseline_free_after_extraction']=sample_baseline(server,handle,record);report['state']='completed';save_report(server,report)
            if key and result is not None:
                # Validate the acknowledged stop branch before sending Grip.
                result['retract_trajectory']=reverse_prefix(server,op['trajectory'],result['held']) if result.get('contact') else reverse_trajectory(op['trajectory'])
                guard(server,handle,record,op.get('force_stop',False))
                contact_branches[key]=result
        elif op['kind']=='grabber':
            if not server.job_grabber.service_is_ready():raise RuntimeError('Grabber service unavailable; no remaining job operations sent')
            if record.get('pen_handling'):
                from .pen_handling import expect_grabber
                expect_grabber(server)
            def command(name):
                requested_at=time.monotonic()
                response=awaited(server,server.job_grabber.call_async(GrabberCommand.Request(command=name,hardware_confirmed=server.hardware)),handle,record,required_sensor=op.get('requires_sensor',False))
                server.get_logger().info('GRABBER_OPERATION '+json.dumps(dict(command=name,success=response.success,message=response.message,pwm_enabled=response.pwm_enabled,pulse_us=response.pulse_us)))
                if not response.success:raise RuntimeError('Grabber rejected operation: '+response.message)
                began=time.monotonic()
                # Server-owned timer remains responsible for off even if this job stops.
                while True:
                    guard(server,handle,record,op.get('requires_sensor',False))
                    status=server.grabber_snapshot(required=True)
                    if status.get('last_error'):raise RuntimeError('Grabber failed: '+status['last_error'])
                    if server.grabber_at>=requested_at and not status.get('grab_pending') and not status.get('moving') and status.get('last_command')==name:break
                    if time.monotonic()-began>6:raise RuntimeError('Grabber operation timed out')
                    time.sleep(.02)
            def settled(duration=.4):
                until=time.monotonic()+duration
                while time.monotonic()<until:guard(server,handle,record,True);time.sleep(.02)
                return float(server.force_snapshot(required=True)['filtered_voltage_v'])
            if op.get('unloaded_check'):
                # The sensor must read unloaded before the grip, and the grip itself must not
                # push the pen onto it; a trapped load later reads as paper contact.
                before=server.force_snapshot(required=True)
                if before.get('contact') or before.get('drop_v',1.)>=GRIP_CLEAR_V:
                    raise RuntimeError(f"Pen still presses on the sensor before grip ({before['filtered_voltage_v']:.2f} V); grip not sent. Back off further and plan again")
                reference=settled(.2);command(op['command']);pushed=reference-settled();regrips=0
                while pushed>=GRIP_CLEAR_V and regrips<2:
                    regrips+=1;server.stage=f'grip pushed the pen ({pushed:.2f} V); regrip {regrips}'
                    if record.get('pen_handling'):expect_grabber(server)
                    command('release');settled(.5)
                    if record.get('pen_handling'):expect_grabber(server)
                    command(op['command']);pushed=reference-settled()
                record['pen_grip_sensor']=dict(before_v=reference,after_v=reference-pushed,regrips=regrips,clear=pushed<GRIP_CLEAR_V)
                server.get_logger().info('GRIP_SENSOR '+json.dumps(record['pen_grip_sensor']))
                if pushed>=GRIP_CLEAR_V:server.get_logger().warn(f'Grip still loads the sensor by {pushed:.2f} V after {regrips} regrips; continuing. Drawing takes its own in-air reference')
            else:command(op['command'])
            settle_until=time.monotonic()+op.get('settle_s',0.)
            while time.monotonic()<settle_until:guard(server,handle,record,op.get('requires_sensor',False));time.sleep(.02)
        elif op['kind']=='wait':
            until=time.monotonic()+op['duration_s']
            while time.monotonic()<until:guard(server,handle,record);time.sleep(.02)
        elif op['kind']=='pen_state_confirmation':pass  # explicit operator action; no hardware command
        elif op['kind']=='pen_sensor_baseline':
            from .pickup_calibration import sample_baseline
            record['pen_sensor_baseline']=sample_baseline(server,handle,record)
        else:raise RuntimeError('Unknown ordered operation: '+op['kind'])
        server.get_logger().info('JOB_EVENT '+json.dumps(dict(event='operation_completed',job_id=record['job']['job_id'],index=index,step_id=op['step_id'],kind=op['kind'])))
    server.job_state.update(state='completed',progress=1.)
