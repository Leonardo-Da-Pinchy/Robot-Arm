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


def guard(server,handle,record,required_sensor=False):
    if handle.is_cancel_requested or server.stop_requested:raise RuntimeError('Job stopped; remaining operations discarded')
    server.check_ready()
    if server.model_changed or server.model!=record['model'] or server.target_editor.revision!=record['target_revision']:raise RuntimeError('Job model/target changed')
    if required_sensor:
        sample=server.force_snapshot(required=True)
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


def reverse_prefix(server,trajectory,held):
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
    result,_,_=server.trace_paths(list(held),[target],'full','polyline',[False],.001,.003,.1,.1,False,True,0.)
    if max(abs(a-b) for a,b in zip(result.joint_trajectory.points[-1].positions,original[0].positions))>.001:raise RuntimeError('Contact extraction did not return to the previewed approach configuration')
    server.validate_states([p.positions for p in result.joint_trajectory.points])
    return result


def run_motion(server,handle,record,op):
    guard(server,handle,record,op.get('requires_sensor',False) or op.get('force_stop',False) or op.get('pressure')=='supervise')
    if op.get('force_stop') and server.force_snapshot(required=True).get('contact'):raise RuntimeError('Sensor is already loaded before insertion; no pickup descent sent')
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
            if op.get('force_stop') and sample.get('contact'):
                # Internal contact hold must not clear an external Stop/cancel.
                future=server.hold.request();event=threading.Event();future.add_done_callback(lambda _:event.set())
                if not event.wait(9):raise RuntimeError('Contact stop hold timed out')
                ok,message=future.result()
                if not ok:raise RuntimeError('Contact stop hold failed: '+message)
                guard(server,handle,record,True)
                held=list(server.hold.applied if server.hardware else server.hold.commanded)
                server.valid(held)
                return dict(contact=True,held=held)
        if time.monotonic()-began>duration+5:raise RuntimeError('Job operation execution timed out')
        if time.monotonic()-scene_at>.5:
            if server.scene_digest()!=record['scene']:raise RuntimeError('Planning scene changed during job')
            scene_at=time.monotonic()
        handle.publish_feedback(ExecutePlan.Feedback(stage=op['name'],progress=float(min(.99,(op['index']+min(1.,(time.monotonic()-began)/max(duration,.01)))/len(record['operations'])))))
        time.sleep(.02)
    outcome=result.result()
    if outcome.status!=4 or outcome.result.error_code!=0:raise RuntimeError('Controller stopped: '+outcome.result.error_string)
    guard(server,handle,record)
    if op.get('force_stop'):
        sample=server.force_snapshot(required=True)
        if sample.get('state')=='overload':raise RuntimeError('Pressure overload at insertion endpoint')
        if op.get('require_contact') and not sample.get('contact'):raise RuntimeError('Insertion height reached without required seating contact; no grip sent')
        return dict(contact=sample.get('contact',False),held=list(points[-1].positions))
    return None


def run_operations(server,handle,record):
    contact_branches={}
    for index,original in enumerate(record['operations']):
        guard(server,handle,record)
        if server.scene_digest()!=record['scene']:raise RuntimeError('Planning scene changed between operations')
        op=dict(original,index=index);guard(server,handle,record,op.get('requires_sensor',False));server.stage=op['name']
        server.job_state.update(state='executing',operation_index=index,operation_count=len(record['operations']),step_index=op['step_index'],step_name=op['name'],progress=index/len(record['operations']))
        server.get_logger().info('JOB_EVENT '+json.dumps(dict(event='operation_started',job_id=record['job']['job_id'],index=index,step_id=op['step_id'],kind=op['kind'],name=op['name'])))
        if op['kind']=='motion':
            key=op.get('pickup_id')
            if op.get('retract') and key in contact_branches:
                op['trajectory']=contact_branches[key]['retract_trajectory']
            result=run_motion(server,handle,record,op)
            if key and result is not None:
                # Validate the acknowledged stop branch before sending Grip.
                result['retract_trajectory']=reverse_prefix(server,op['trajectory'],result['held']) if result.get('contact') else reverse_trajectory(op['trajectory'])
                guard(server,handle,record,op.get('force_stop',False))
                contact_branches[key]=result
        elif op['kind']=='grabber':
            if not server.job_grabber.service_is_ready():raise RuntimeError('Grabber service unavailable; no remaining job operations sent')
            requested_at=time.monotonic()
            response=awaited(server,server.job_grabber.call_async(GrabberCommand.Request(command=op['command'],hardware_confirmed=server.hardware)),handle,record,required_sensor=op.get('requires_sensor',False))
            if not response.success:raise RuntimeError('Grabber rejected operation: '+response.message)
            began=time.monotonic()
            # Server-owned timer remains responsible for off even if this job stops.
            while True:
                guard(server,handle,record,op.get('requires_sensor',False))
                status=server.grabber_snapshot(required=True)
                if status.get('last_error'):raise RuntimeError('Grabber failed: '+status['last_error'])
                if server.grabber_at>=requested_at and not status.get('grab_pending') and not status.get('moving') and status.get('last_command')==op['command']:break
                if time.monotonic()-began>6:raise RuntimeError('Grabber operation timed out')
                time.sleep(.02)
        elif op['kind']=='wait':
            until=time.monotonic()+op['duration_s']
            while time.monotonic()<until:guard(server,handle,record);time.sleep(.02)
        server.get_logger().info('JOB_EVENT '+json.dumps(dict(event='operation_completed',job_id=record['job']['job_id'],index=index,step_id=op['step_id'],kind=op['kind'])))
    server.job_state.update(state='completed',progress=1.)
