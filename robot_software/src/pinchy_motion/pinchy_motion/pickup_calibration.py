"""Bounded conditional seating checks through the existing job execution owner.

No independent motor writer. Every conditional segment is planned/collision-
checked while held and must stay inside the previewed axial probe corridor.
Calibration records never silently change the TCP, URDF or force calibration.
"""
import copy,json,os,time,uuid
from pathlib import Path
import numpy as np
from pinchy_bringup.control_contract import JOINTS
from .job_operations import guard,run_motion


def save_report(server,report):
    server.pickup_calibration=copy.deepcopy(report)
    folder=Path.home()/'.ros/pinchy_pickup';folder.mkdir(parents=True,exist_ok=True)
    path=folder/(report['session_id']+'.json');temporary=path.with_suffix('.tmp')
    temporary.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');os.replace(temporary,path)
    server.pickup_calibration['report_file']=str(path)


def pose(server,q):return server.ik_solver.evaluate(q)[0]


def observation(server,label,held):
    sample=server.force_snapshot(required=True)
    measured=[server.actual[n] for n in JOINTS] if hasattr(server,'actual') else list(held)
    return dict(phase=label,time_unix=time.time(),commanded_joint_positions=list(held),measured_joint_positions=measured,modeled_tip_xyz_m=pose(server,measured)[:3,3].tolist(),voltage_v=sample.get('voltage_v'),filtered_voltage_v=sample.get('filtered_voltage_v'),sensor_sequence=sample.get('sequence'),contact=sample.get('contact'))


def held(server):return list(server.hold.applied if server.hardware else server.hold.commanded)


def sample_baseline(server,handle,record):
    samples=[];seq=None;deadline=time.monotonic()+.2
    while time.monotonic()<deadline:
        guard(server,handle,record,True);s=server.force_snapshot(required=True)
        if s.get('contact'):raise RuntimeError('Pickup baseline is loaded; inspect pen/rack instead of taring away contact')
        if s.get('sequence')!=seq:samples.append(s['voltage_v']);seq=s.get('sequence')
        time.sleep(.02)
    if len(samples)<3:raise RuntimeError('Insufficient fresh baseline samples')
    return dict(median_v=float(np.median(samples)),peak_to_peak_v=float(np.ptp(samples)),samples=len(samples))


def segment(server,handle,record,op,start,target,event):
    guard(server,handle,record,True)
    template=op['trajectory'];a=pose(server,template.joint_trajectory.points[0].positions);b=pose(server,template.joint_trajectory.points[-1].positions)
    axis=b[:3,3]-a[:3,3];length=np.linalg.norm(axis)
    if length<1e-8:raise RuntimeError('Empty pickup probe corridor')
    axis/=length
    for matrix in (pose(server,start),target):
        progress=float((matrix[:3,3]-a[:3,3])@axis)
        if not -.0002<=progress<=length+.0002 or np.linalg.norm(matrix[:3,3]-a[:3,3]-progress*axis)>.0002:raise RuntimeError('Conditional pickup move leaves previewed probe corridor')
        if np.linalg.norm(matrix[:3,2]-a[:3,2])>.002:raise RuntimeError('Conditional pickup orientation left previewed axis')
    from .job_planning import stamped
    trajectory,_,_=server.trace_paths(start,[stamped(target)],'full','polyline',[False],op['settings']['probe_speed_m_s'],.003,.1,.1,False,True,0.)
    # trace_paths validates continuously; retain an explicit branch check before dispatch.
    server.validate_states([p.positions for p in trajectory.joint_trajectory.points])
    actual=dict(op,kind='motion',trajectory=trajectory,force_stop=event=='contact',sensor_event=event,require_contact=event=='contact',requires_sensor=True)
    return run_motion(server,handle,record,actual)


def probe_axis(server,op):
    points=op['trajectory'].joint_trajectory.points
    axis=pose(server,points[-1].positions)[:3,3]-pose(server,points[0].positions)[:3,3]
    length=np.linalg.norm(axis)
    if length<1e-8:raise RuntimeError('Empty pickup probe corridor')
    return axis/length


def unload(server,handle,record,op,start):
    if not server.force_snapshot(required=True).get('contact'):return dict(held=list(start),released=True)
    target=pose(server,start).copy();target[:3,3]-=probe_axis(server,op)*op['settings']['backoff_m']
    return segment(server,handle,record,op,start,target,'release')


def calibrate_probe(server,handle,record,op):
    report=dict(schema_version=1,session_id=uuid.uuid4().hex,job_id=record['job']['job_id'],holder=op['settings']['holder'],hardware=server.hardware,state='probing',settings=op['settings'],contacts=[],releases=[],tcp_correction_applied=False,force_calibrated=False)
    try:
        report['baseline_before_grip']=sample_baseline(server,handle,record);save_report(server,report)
        target=pose(server,op['trajectory'].joint_trajectory.points[-1].positions)
        for cycle in range(op['settings']['calibration_cycles']):
            server.stage=f"Pickup seating contact {cycle+1}/{op['settings']['calibration_cycles']}"
            server.job_state['step_name']=server.stage
            result=segment(server,handle,record,op,held(server),target,'contact')
            report['contacts'].append(observation(server,'seating contact',result['held']))
            if cycle+1<op['settings']['calibration_cycles']:
                server.stage='Pickup unload until contact clears';server.job_state['step_name']=server.stage
                released=unload(server,handle,record,op,result['held']);report['releases'].append(observation(server,'contact released',released['held']))
            save_report(server,report)
        points=np.array([r['modeled_tip_xyz_m'] for r in report['contacts']]);axis=probe_axis(server,op)
        axial=points@axis;spread=float(np.ptp(axial));report['contact_height_spread_m']=spread
        if spread>op['settings']['repeatability_m']:raise RuntimeError('Pickup contact positions are not repeatable within the requested tolerance; no grip sent')
        report['state']='seating_checked';save_report(server,report)
        return dict(contact=True,held=result['held'],report=report)
    except Exception as e:
        report.update(state='failed',error=str(e));save_report(server,report);raise


def verify_grip(server,handle,record,op,branch):
    report=copy.deepcopy(branch['report'])
    try:
        server.stage='Pickup post-grip unload check';server.job_state['step_name']=server.stage
        report['after_grip_before_motion']=observation(server,'grip completed',held(server))
        released=unload(server,handle,record,op,held(server));report['post_grip_release']=observation(server,'post-grip unloaded',released['held'])
        report['baseline_after_grip_supported']=sample_baseline(server,handle,record)
        server.stage='Pickup slow post-grip support check';server.job_state['step_name']=server.stage
        target=pose(server,op['trajectory'].joint_trajectory.points[-1].positions)
        result=segment(server,handle,record,op,released['held'],target,'contact')
        report['post_grip_contact']=observation(server,'post-grip contact',result['held'])
        # This is a diagnostic shift, not a correction to tool length or force.
        before=np.median([r['modeled_tip_xyz_m'] for r in report['contacts']],axis=0)
        report['post_grip_contact_shift_m']=float((np.array(report['post_grip_contact']['modeled_tip_xyz_m'])-before)@probe_axis(server,op))
        if abs(report['post_grip_contact_shift_m'])>op['settings']['repeatability_m']:raise RuntimeError('Gripping shifted the seating reference beyond tolerance; inspect before drawing')
        report['state']='post_grip_checked';save_report(server,report)
        return dict(contact=True,held=result['held'],report=report)
    except Exception as e:
        report.update(state='failed',error=str(e));save_report(server,report);raise
