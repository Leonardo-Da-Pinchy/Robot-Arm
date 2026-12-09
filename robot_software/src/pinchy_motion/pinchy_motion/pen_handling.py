"""Attended, one-step-at-a-time pen pickup / air-drop return state machine.

Plans are ordinary single-use shared-gateway plans. Inventory changes only on
successful execution/explicit operator confirmation, never on preview or PWM alone.
"""
import copy,hashlib,json,math,re,time
import numpy as np
from pinchy_bringup.control_contract import JOINTS
from .pickup import normalize_pickup,poses,qualified,insertion_axis,drop_pose
from .pickup_transit import staging,joint_line
from .geometry import sampled_positions

def normalize(data):
    keys={'session_id','index','action','target_holder','declared_held','settings','drop_height_m'}
    if not isinstance(data,dict) or set(data)!=keys:raise ValueError('Invalid pen-handling request fields')
    d=copy.deepcopy(data)
    if not isinstance(d['session_id'],str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,80}',d['session_id']):raise ValueError('Invalid handling session ID')
    if type(d['index']) is not int or not 0<=d['index']<64:raise ValueError('Invalid handling step index')
    if d['action'] not in ('pickup','return','change'):raise ValueError('Unknown pen-handling action')
    if d['target_holder'] not in ('pen_hole_1','pen_hole_2','pen_hole_3'):raise ValueError('Unknown target holder')
    if type(d['declared_held']) is not int or not 0<=d['declared_held']<=3:raise ValueError('Confirm Empty or the currently held marker first')
    if type(d['drop_height_m']) not in (int,float) or not math.isfinite(d['drop_height_m']) or not .01<=d['drop_height_m']<=.05:raise ValueError('Drop height must be 10..50 mm above the hole opening')
    d['settings']=normalize_pickup(d['settings'])
    if not d['settings']['use_staging']:raise ValueError('Stepwise handling requires the reviewed lift/staging sequence')
    if d['action'] in ('pickup','change') and (not d['settings']['stop_on_contact'] or not d['settings']['require_contact'] or d['settings']['calibration_cycles']<1):raise ValueError('Stepwise pickup requires bounded contact stopping and at least one seating touch')
    return d

def sequence(data):
    """Pure description: no IK, ROS service, servo or inventory mutation."""
    d=normalize(data);held=d['declared_held'];target=int(d['target_holder'][-1]);rows=[]
    def add(kind,title,detail,holder=None,**extra):rows.append(dict(kind=kind,title=title,detail=detail,holder=holder,**extra))
    add('confirm_inventory','Confirm held marker','Operator confirmation only; no movement. Confirm the actual empty gripper or marker index.',value=held)
    if d['action']=='pickup' and held:raise ValueError('Pickup requires Empty; choose Change marker to return the held pen first')
    if d['action']=='return' and not held:raise ValueError('Return requires a known held marker')
    def transit(holder):
        add('transfer','Move clear and to rack','Checked joint motion up/toward the base, then saved rack staging. Limits: 60°/s, 180°/s². No separate level-in-place step.',holder)
    if held and (d['action']=='return' or held!=target):
        h='pen_hole_'+str(held);transit(h)
        add('return_hover','Move to drop hover','Return to the held marker pickup approach, including saved XY tuning and raised height. Release there; no downward seating move.',h)
        add('drop','Release marker and pause','Inspect the correct empty hole first. Release, then pause 0.5 s; confirm the actual drop next.',h)
        add('confirm_drop','Confirm marker dropped','Inspect the marker in its slot and the empty gripper. Confirmation only; no motion.',h,value=0)
        add('stage','Return to joint staging','Straight joint-space move; joint 5 = 0°.',h)
    if d['action']!='return' and (held!=target or not held):
        h=d['target_holder']
        if not held:transit(h)
        add('pickup_approach','Move above selected marker','Checks the full insertion corridor first, then the saved joint transfer at 60°/s and 180°/s².',h)
        add('open','Open gripper','Existing 1200 µs release action; no IK.',h)
        basic=d['settings']['calibration_cycles']==1 and not d['settings']['post_grip_check']
        if not basic:add('preinsert','Lower to probe corridor','Straight, fixed-direction insertion; unexpected early contact stops the routine.',h)
        if not basic:add('baseline','Read unloaded sensor baseline','Read fresh voltage samples while held; no IK, motor or servo command.',h)
        cycles=max(1,d['settings']['calibration_cycles'])
        for i in range(cycles):
            if i:add('unload',f'Unload before touch {i+1}','Back off until contact clears, within the configured limit.',h)
            add('touch','Insert until sensor contact' if basic else f'Seating touch {i+1}','Read unloaded signal, then insert on the checked branch at the insertion speed; sensor contact stops anywhere along this bounded move.' if basic else 'Slow bounded descent until contact; records actual stopped position and voltage.',h)
        # Gripping while still pressed on the sensor traps that load in the grip; it then reads as paper contact when drawing.
        if basic:add('unload','Back off until sensor clears','Lift along the insertion line until contact clears, within the configured limit, so the grip does not trap load on the sensor.',h)
        add('grip','Grip marker','Servo only: 1800 µs for one second, then PWM off. The sensor must read unloaded first; if the grip pushes the pen onto it, it reopens and grips again (twice at most).',h)
        if d['settings']['post_grip_check']:
            add('post_unload','Unload after grip','Bounded lift until contact clears; requires a verified supporting rack.',h)
            add('baseline','Read supported unloaded baseline','Read the unloaded voltage after gripping; no robot movement.',h)
            add('post_touch','Check seating after grip','Slow recontact within the original insertion corridor; checks seating shift.',h)
        add('extract','Extract marker straight up','Fixed return up the checked insertion branch to the raised approach; pen-shape collisions are omitted only for this vertical extraction when configured.',h)
        if not basic:add('baseline','Read lifted marker baseline','Read pressure with the marker clear of its holder; no robot movement.',h)
        add('confirm_pickup','Confirm marker retained','Inspect that the selected marker remains held with PWM off. Confirmation only.',h,value=target)
        add('stage','Return to joint staging','Straight joint-space move; joint 5 = 0°.',h)
    if len(rows)>64:raise ValueError('Handling sequence exceeds 64 steps')
    return rows

def fingerprint(data):return hashlib.sha256(json.dumps({k:v for k,v in data.items() if k!='index'},sort_keys=True,allow_nan=False).encode()).hexdigest()

def session_for(server,data):
    from .rack_teaching import revision,check_revision
    d=normalize(data);digest=fingerprint(d);current=getattr(server,'pen_handling_session',None)
    if current is None or current['id']!=d['session_id']:
        if d['index']!=0:raise ValueError('Start with the inventory confirmation step')
        current=dict(id=d['session_id'],digest=digest,index=0,model=server.model,anchors={},contacts=[],invalid=False,rack_teaching_revision=revision())
        server.pen_handling_session=current
    if current['digest']!=digest or current['model']!=server.model:raise ValueError('Handling settings/model changed; restart from inventory confirmation')
    check_revision(current)
    if current['invalid'] or d['index']!=current['index']:raise ValueError('This is not the next handling step; reset and confirm inventory after Stop/error')
    rows=sequence(d)
    if d['index']>=len(rows):raise ValueError('Handling routine already completed')
    return d,current,rows,rows[d['index']]

def current_pose(server,start):return server.ik_solver.evaluate(start)[0].copy()

def cartesian(server,start,target,speed,mode='full'):
    from .job_planning import stamped,stationary
    current=current_pose(server,start)
    if np.linalg.norm(target[:3,3]-current[:3,3])<1e-5:
        if np.linalg.norm(target[:3,2]-current[:3,2])>.002:raise ValueError('Unexpected rotation-only handling trace')
        return stationary(start,.1)
    path,_,_=server.trace_paths(start,[stamped(target)],mode,'polyline',[False],speed,.03 if speed>=.01 else .003,.1,.1,False,False,0.)
    return path

def extraction(server,start,anchors,settings):
    """Plan the same axial line with BOTH joint endpoints fixed.

    Pose-only re-solving can return a different redundant wrist configuration
    despite reaching the right XYZ. Anchor the exact executed approach joints
    and project a continuous interior instead of relaxing the endpoint check.
    """
    from .paths import CartesianCurve,timed_trace
    from .job_planning import stationary
    if 'pickup_top_q' not in anchors:raise ValueError('No executed approach configuration available')
    end=list(anchors['pickup_top_q']);now=current_pose(server,start);top=current_pose(server,end);bottom=anchors['pickup_bottom']
    axis=bottom[:3,3]-top[:3,3];axis/=np.linalg.norm(axis);delta=now[:3,3]-top[:3,3];progress=float(delta@axis)
    if not -.0002<=progress<=settings['insertion_m']+.0002 or np.linalg.norm(delta-progress*axis)>.0002 or np.linalg.norm(now[:3,2]-top[:3,2])>.002:raise ValueError('Extraction start left the verified insertion axis')
    length=np.linalg.norm(top[:3,3]-now[:3,3])
    if length<1e-5:
        if max(abs(a-b) for a,b in zip(start,end))>.001:raise ValueError('Tip is at approach height but its joint configuration changed')
        return stationary(start,.1)
    if anchors.get('pickup_corridor') is not None:
        from .rack_insertion import axial_path
        from .tool_payload import mode as payload_mode
        path=axial_path(server,start,top,settings,anchors['pickup_corridor'],settings['speed_m_s'],fixed_branch=True)
        if max(abs(a-b) for a,b in zip(path.joint_trajectory.points[-1].positions,end))>1e-6:raise RuntimeError('Extraction lost its fixed approach joint endpoint')
        return path
    curve=CartesianCurve([now,top]);count=max(3,int(math.ceil(length/.0005))+1,int(math.ceil(max(abs(a-b) for a,b in zip(start,end))/.05))+1)
    distances=np.linspace(0,curve.length,count);positions=[np.asarray(start)]
    for distance in distances[1:]:
        if server.stop_requested or server.model_changed:raise RuntimeError('Stopped during extraction planning')
        fraction=distance/curve.length;seed=(1-fraction)*np.asarray(start)+fraction*np.asarray(end)
        def valid(q):
            if max(abs(np.asarray(q)-positions[-1]))>.15:return False
            try:server.valid(q);return True
            except (RuntimeError,ValueError):return False
        q=end if distance==distances[-1] else server.ik_solver.search(curve.evaluate(distance,'tool_axis'),seed,'tool_axis',valid=valid,stop=lambda:server.stop_requested or server.model_changed,budget=.3,attempts=2,position_tolerance=1e-6,angle_tolerance=1e-5)
        if q is None or not valid(q):raise RuntimeError('No continuous extraction to the exact original approach joints')
        positions.append(np.asarray(q))
    path,_=timed_trace(curve,distances,np.array(positions),server.ik_solver,server.limits,'tool_axis',settings['speed_m_s'],.003,[False],.1,.1,False,False,stop=lambda:server.stop_requested or server.model_changed)
    if max(abs(a-b) for a,b in zip(path.joint_trajectory.points[-1].positions,end))>1e-6:raise RuntimeError('Extraction lost its fixed approach joint endpoint')
    samples=list(sampled_positions(path))
    for q in samples:
        pose=current_pose(server,q);offset=pose[:3,3]-top[:3,3];depth=float(offset@axis)
        if not -.0002<=depth<=progress+.0002 or np.linalg.norm(offset-depth*axis)>.0002 or np.linalg.norm(pose[:3,2]-top[:3,2])>.002:raise RuntimeError('Retimed extraction left the verified straight insertion corridor')
    server.validate_states(samples);return path

def attended_contact_status(server,settings):
    """Owner-authorized attended execution; qualification is informational.

    Fresh feedback and overload checks remain hard execution requirements.
    Never marks physical calibration verified or changes autonomous-job policy.
    """
    sample=server.force_snapshot(required=True)
    if sample.get('valid') is not True:raise RuntimeError('Fresh valid force sensor required for attended pickup')
    if sample.get('state')=='overload':raise RuntimeError('Pressure overload; attended pickup stopped')
    try:qualified(server.get_parameter('pickup_config').value,server.model,settings,sample)
    except (ValueError,FileNotFoundError) as error:return str(error)
    return None


def compile_step(server,data,start):
    """Build exactly one logical operation; never plan unrelated future phases."""
    from .job_planning import stamped,stationary
    from .geometry import forward_kinematics
    d,s,rows,row=session_for(server,data);settings=dict(d['settings'],holder=row['holder'] or d['target_holder']);kind=row['kind'];anchors=copy.deepcopy(s['anchors']);target=current_pose(server,start)
    meta=dict(session_id=s['id'],digest=s['digest'],index=d['index'],kind=kind,holder=row['holder'],update={},row=row)
    op=dict(kind='motion');path=None;errors=[]
    sensor_steps={'preinsert','touch','unload','grip','post_unload','post_touch','extract'}
    if server.hardware and kind in sensor_steps:
        meta['contact_calibration_note']=attended_contact_status(server,settings)
    if kind.startswith('confirm_'):
        op=dict(kind='pen_state_confirmation');path=stationary(start,.1);meta['value']=row['value']
    elif kind in ('open','grip','drop'):
        status=server.grabber_snapshot(required=True);command='grab' if kind=='grip' else 'release'
        if not status.get(command+'_configured'):raise ValueError('Grabber endpoint not configured: '+command)
        if kind=='drop':
            check_drop_pose(server,start,anchors)
        op=dict(kind='grabber',command=command,requires_sensor=kind=='grip',unloaded_check=kind=='grip',settle_s=.5 if kind=='drop' else 0.);path=stationary(start,(status.get('grab_pwm_seconds') or 1.)+1 if kind=='grip' else .5)
    elif kind=='drop_wait':op=dict(kind='wait',duration_s=.5);path=stationary(start,.5)
    elif kind=='baseline':op=dict(kind='pen_sensor_baseline',requires_sensor=True);path=stationary(start,.2)
    elif kind=='transfer':
        from .rack_transfer import transfer_to_stage
        path,source=transfer_to_stage(server,start,settings);meta['transfer_source']=source
    elif kind=='stage':
        stage_q,_=staging(server,settings);path=joint_line(server,start,stage_q)
    elif kind in ('pickup_approach','return_hover'):
        if kind=='pickup_approach':
            top,bottom=poses(server.root,settings);target=top
            meta['update']=dict(pickup_top=top,pickup_bottom=bottom)
        else:
            hover=drop_pose(server.root,row['holder']);target=hover;meta['update']=dict(return_hover=hover)
        from .rack_transfer import rack_path
        path,source=rack_path(server,start,target,row['holder'],'drop' if kind=='return_hover' else 'approach',settings if kind=='pickup_approach' else None);meta['transfer_source']=source
        end=path.joint_trajectory.points[-1].positions
        if kind=='pickup_approach':meta['update'].update(pickup_top_q=list(end),pickup_corridor=server.last_rack_corridor)
    elif kind in ('preinsert','touch','post_touch'):
        bottom=anchors.get('pickup_bottom')
        if bottom is None:raise ValueError('Execute the rack approach before inserting')
        target[:3,3]=bottom[:3,3]
        if kind=='preinsert':target[:3,3]-=insertion_axis(anchors['pickup_top'],anchors['pickup_bottom'])*settings['probe_span_m']
        from .rack_insertion import axial_path
        basic=settings['calibration_cycles']==1 and not settings['post_grip_check']
        path=axial_path(server,start,target,settings,anchors['pickup_corridor'],settings['speed_m_s'] if kind=='preinsert' or basic else settings['probe_speed_m_s'],fixed_branch=True)
        op.update(requires_sensor=True)
        if kind=='preinsert':op.update(abort_on_contact=True)
        else:
            op.update(force_stop=True,require_contact=True,sensor_event='contact')
            if settings['calibration_cycles']==1 and not settings['post_grip_check']:op['baseline_before']=True
    elif kind in ('unload','post_unload'):
        sample=server.force_snapshot(required=True)
        if not sample.get('contact'):path=stationary(start,.1);op=dict(kind='wait',duration_s=.1,requires_sensor=True)
        else:
            target[:3,3]-=insertion_axis(anchors['pickup_top'],anchors['pickup_bottom'])*settings['backoff_m'];path=cartesian(server,start,target,settings['probe_speed_m_s'],'tool_axis');op.update(requires_sensor=True,sensor_event='release')
    elif kind=='extract':
        path=extraction(server,start,anchors,settings);op.update(requires_sensor=True)
        from .tool_payload import mode as payload_mode
        if settings['calibration_cycles']==1 and not settings['post_grip_check'] and payload_mode(server)!='vertical_extract':op['baseline_after']=True
    else:raise ValueError('Unknown handling step: '+kind)
    if kind in ('touch','unload','post_touch','post_unload'):
        # Both planned endpoints remain inside the originally previewed slow
        # corridor; never back out farther or press deeper based on the sensor.
        bottom=anchors['pickup_bottom'];axis=insertion_axis(anchors['pickup_top'],anchors['pickup_bottom']);span=settings['insertion_m'] if kind in ('touch','unload') and settings['calibration_cycles']==1 and not settings['post_grip_check'] else settings['probe_span_m'];top=bottom[:3,3]-axis*span
        for q in (start,path.joint_trajectory.points[-1].positions):
            point=current_pose(server,q)[:3,3];progress=float((point-top)@axis)
            if not -.0002<=progress<=span+.0002 or np.linalg.norm(point-top-progress*axis)>.0002:raise ValueError('Sensor move would leave the original probe corridor')
    if op['kind']=='motion':
        # Joint-transfer helpers already checked every interpolated sample.
        # The shared job finalizer checks the resulting trajectory again; do
        # not add a third identical collision pass for these simple transfers.
        if kind not in ('transfer','stage','pickup_approach','return_hover','preinsert','touch','post_touch') and not (kind=='extract' and anchors.get('pickup_corridor') is not None):server.validate_states(sampled_positions(path),lambda:server.stop_requested or server.model_changed)
        if kind in ('stage','transfer') and max(abs(a-b) for a,b in zip(path.joint_trajectory.points[0].positions,path.joint_trajectory.points[-1].positions))<1e-10:
            op=dict(kind='wait',duration_s=.1);meta['no_motion_needed']=True
    meta['settings']=settings
    return op,path,errors,meta,dict(current_step=d['index'],total_steps=len(rows),title=row['title'],detail=row['detail'],steps=[r['title'] for r in rows])

def check_drop_pose(server,start,anchors):
    if 'return_hover' not in anchors:raise ValueError('No executed drop-hover approach')
    actual=current_pose(server,start);expected=anchors['return_hover']
    if np.linalg.norm(actual[:3,3]-expected[:3,3])>.002 or np.linalg.norm(actual[:3,2]-expected[:3,2])>.02:raise ValueError('Marker tip is not at the planned drop hover; realign before Release')

def validate_execution(server,record):
    meta=record.get('pen_handling')
    if not meta:return
    s=getattr(server,'pen_handling_session',None)
    if s is None or s['invalid'] or (s['id'],s['digest'],s['index'])!=(meta['session_id'],meta['digest'],meta['index']):raise RuntimeError('Handling step is stale/out of order; plan the current step again')
    if meta['kind']=='extract':
        from .tool_payload import mode as payload_mode,vertical_extraction_ignores_pen
        expected='vertical_extract' if vertical_extraction_ignores_pen() else 'loaded'
        if payload_mode(server)!=expected:raise RuntimeError('Extraction collision policy changed; plan this step again')
    if meta['kind']=='drop':check_drop_pose(server,[server.actual[n] for n in JOINTS],s['anchors'])
    if server.hardware and meta['kind'] in ('preinsert','touch','unload','grip','post_unload','post_touch','extract'):
        attended_contact_status(server,meta['settings'])

def commit(server,record):
    meta=record.get('pen_handling')
    if not meta:return
    validate_execution_order_only(server,meta);s=server.pen_handling_session;kind=meta['kind'];s['anchors'].update(meta['update'])
    if kind in ('confirm_inventory','confirm_drop','confirm_pickup'):server.pen_inventory=dict(held=meta['value'],source='operator_confirmation',time_unix=time.time())
    elif kind in ('grip','drop'):server.pen_inventory=dict(held=None,source='awaiting_operator_confirmation',time_unix=time.time())
    if kind in ('preinsert','touch','post_touch'):
        # Keep the checked descent for inspection. Extraction separately fixes
        # the actual start and exact original approach joint configuration.
        from .paths import concatenate
        trajectory=record['operations'][0]['trajectory']
        if kind=='preinsert':s['anchors']['descent']=copy.deepcopy(trajectory)
        elif kind=='touch' and len(s['contacts'])==0:s['anchors']['descent']=concatenate([s['anchors']['descent'],trajectory]) if 'descent' in s['anchors'] else copy.deepcopy(trajectory)
        if kind in ('touch','post_touch'):
            event=record.get('pen_sensor_event')
            if not event or not event.get('contact') or not event.get('sensor_sample',{}).get('valid'):raise RuntimeError('No acknowledged contact event to record')
            # Record the fresh sample that caused the acknowledged stop, not a
            # later snapshot aged by post-motion collision/log bookkeeping.
            q=event['held'];t=current_pose(server,q);sample=event['sensor_sample'];s['contacts'].append(dict(kind=kind,xyz=t[:3,3].tolist(),voltage=sample.get('voltage_v'),sensor_sequence=sample.get('sequence')))
            points=np.array([r['xyz'] for r in s['contacts']]);bottom=s['anchors']['pickup_bottom'];top=s['anchors'].get('pickup_top');axis=bottom[:3,2] if top is None else bottom[:3,3]-top[:3,3];axis=axis/np.linalg.norm(axis)
            if np.ptp(points@axis)>meta['settings']['repeatability_m']:raise RuntimeError('Seating positions exceed repeatability tolerance; stop and inspect')
    if kind=='pickup_approach':s['contacts']=[]
    if kind=='baseline' or record.get('pen_sensor_baseline') is not None:s.setdefault('baselines',[]).append(record.get('pen_sensor_baseline'))
    s['index']+=1;server.get_logger().info('PEN_HANDLING_EVENT '+json.dumps(dict(event='step_completed',session_id=s['id'],index=meta['index'],kind=kind,inventory=server.pen_inventory)))

def validate_execution_order_only(server,meta):
    from .rack_teaching import check_revision
    s=server.pen_handling_session
    check_revision(s)
    if s['invalid'] or (s['id'],s['digest'],s['index'])!=(meta['session_id'],meta['digest'],meta['index']):raise RuntimeError('Handling session changed during execution')

def failed(server,record):
    if record is not None and record.get('pen_handling'):
        s=getattr(server,'pen_handling_session',None)
        if s:s['invalid']=True
        if record['pen_handling']['kind'] in ('grip','drop'):server.pen_inventory=dict(held=None,source='interrupted_grip_or_release',time_unix=time.time())
        server.pen_handling_expected_grabber=None

def expect_grabber(server):
    sample=server.grabber_snapshot(required=True);signature=(sample.get('server_session_id'),sample.get('command_sequence'))
    server.pen_handling_expected_grabber=(signature[0],signature[1]+1) if isinstance(signature[1],int) else None

def observe_grabber(server,sample):
    signature=(sample.get('server_session_id'),sample.get('command_sequence'));previous=getattr(server,'pen_handling_grabber_signature',None)
    server.pen_handling_grabber_signature=signature
    if previous is None or previous==signature:return
    if signature==getattr(server,'pen_handling_expected_grabber',None):server.pen_handling_expected_grabber=None;return
    server.pen_inventory=dict(held=None,source='external_grabber_command_or_restart',time_unix=time.time())
    s=getattr(server,'pen_handling_session',None)
    if s:s['invalid']=True

def status(server):
    s=getattr(server,'pen_handling_session',None)
    return dict(inventory=copy.deepcopy(getattr(server,'pen_inventory',dict(held=None,source='startup_unknown'))),session=None if s is None else dict(id=s['id'],index=s['index'],invalid=s['invalid'],contacts=copy.deepcopy(s['contacts']),baselines=copy.deepcopy(s.get('baselines',[]))))
