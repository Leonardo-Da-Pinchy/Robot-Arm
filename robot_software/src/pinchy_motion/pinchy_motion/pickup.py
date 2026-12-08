"""Bounded rack pickup geometry in the shared nominal TCP convention."""
import math,copy
import numpy as np
from .geometry import forward_kinematics
from pinchy_bringup.control_contract import JOINTS


def normalize_pickup(data):
    if not isinstance(data,dict) or set(data)-{'holder','clearance_m','insertion_m','speed_m_s','stop_on_contact','require_contact','hardware_qualified','calibration_cycles','probe_span_m','backoff_m','probe_speed_m_s','repeatability_m','post_grip_check','use_staging','clearance_height_m','staging_joint_deg','seating_offset_m'}:raise ValueError('Invalid pickup settings')
    d=dict(holder='pen_hole_1',clearance_m=.060,insertion_m=.060,speed_m_s=.004,stop_on_contact=True,require_contact=False,hardware_qualified=False,calibration_cycles=0,probe_span_m=.003,backoff_m=.001,probe_speed_m_s=.0005,repeatability_m=.0003,post_grip_check=False);d.update(data)
    from .rack_teaching import default_depth
    taught_depth=default_depth(d['holder'])
    if taught_depth is not None:
        for key in ('clearance_m','insertion_m'):
            if key not in data:d[key]=taught_depth
    d.setdefault('use_staging',False);d.setdefault('clearance_height_m',.28);d.setdefault('staging_joint_deg',None)
    if type(d['use_staging']) is not bool:raise ValueError('Staging flag must be boolean')
    if type(d['clearance_height_m']) not in (int,float) or not math.isfinite(d['clearance_height_m']) or not .15<=d['clearance_height_m']<=.45:raise ValueError('Table clearance must be 150..450 mm')
    if d['staging_joint_deg'] is not None and (not isinstance(d['staging_joint_deg'],list) or len(d['staging_joint_deg'])!=6 or any(type(v) not in (int,float) or not math.isfinite(v) for v in d['staging_joint_deg'])):raise ValueError('Staging needs six finite joint angles in degrees')
    if d['staging_joint_deg'] is not None and abs(d['staging_joint_deg'][4])>1e-8:raise ValueError('Staging joint 5 must be zero')
    if d['holder'] not in ('pen_hole_1','pen_hole_2','pen_hole_3'):raise ValueError('Unknown pen holder')
    # Explicit nominal CAD fit correction, not a measured pressure/contact zero.
    d.setdefault('seating_offset_m',None)
    if d['seating_offset_m'] is not None and (type(d['seating_offset_m']) not in (int,float) or not math.isfinite(d['seating_offset_m']) or not 0<=d['seating_offset_m']<=.005):raise ValueError('Seating offset must be 0..5 mm')
    for k,lo,hi in [('clearance_m',.001 if taught_depth is not None else .05,.15),('insertion_m',.001,.10),('speed_m_s',.0001,.004),('probe_span_m',.001,.005),('backoff_m',.0002,.002),('probe_speed_m_s',.0001,.001),('repeatability_m',.0001,.001)]:
        if type(d[k]) not in (int,float) or not math.isfinite(d[k]) or not lo<=d[k]<=hi:raise ValueError('Pickup '+k+' outside bounded range')
    if d['insertion_m']>d['clearance_m']:raise ValueError('Insertion cannot extend the modeled nib below the seated-nib datum')
    for k in ('stop_on_contact','require_contact','hardware_qualified','post_grip_check'):
        if type(d[k]) is not bool:raise ValueError('Pickup flags must be booleans')
    if d['require_contact'] and not d['stop_on_contact']:raise ValueError('Required contact needs force stopping enabled')
    if type(d['calibration_cycles']) is not int or not 0<=d['calibration_cycles']<=3:raise ValueError('Calibration cycles must be 0..3')
    if d['calibration_cycles'] and (not d['stop_on_contact'] or not d['require_contact']):raise ValueError('Pickup calibration requires fresh seating contact')
    if d['calibration_cycles'] and (d['probe_span_m']>d['insertion_m'] or d['backoff_m']>d['probe_span_m']):raise ValueError('Probe/backoff must fit inside insertion corridor')
    if d['post_grip_check'] and not d['calibration_cycles']:raise ValueError('Post-grip check needs calibrated pickup')
    # A manifest is untrusted input and cannot qualify physical contact.
    if d['hardware_qualified']:raise ValueError('Hardware qualification belongs in reviewed server configuration, never a job')
    return d


def poses(root,settings):
    """TCP at seated nib + axial clearance; same line/orientation on both legs.

    The modeled pen is retained as a conservative empty-tool envelope. No rack
    collision exclusions or grasp contact exemptions are added.
    """
    d=normalize_pickup(settings)
    from .rack_teaching import taught_seat
    seated=taught_seat(root,d['holder'])
    taught=seated is not None
    if taught:
        from .rack_teaching import active_record
        record=active_record(root,d['holder'])
        if record.get('planning_mode')=='top_vertical':
            minimum=record['vertical_span_m']+record.get('approach_above_m',0.)
            if d['clearance_m']<minimum-1e-8:raise ValueError('Approach must be at least '+str(round(record.get('approach_above_m',0.)*1000))+' mm above the saved TOP; reset the pickup settings')
            top=seated.copy();top[2,3]+=d['clearance_m'];bottom=top.copy();bottom[2,3]-=d['insertion_m']
            if d['seating_offset_m'] not in (None,0.):raise ValueError('Vertical taught pickup does not use nominal seating offsets')
            return top,bottom
    if not taught:seated=forward_kinematics(root,dict.fromkeys(JOINTS,0.),d['holder']+'_tip')
    axis=seated[:3,2]
    if not taught and axis[2]>-.999:raise ValueError('Pickup rack axis must point down in base_link')
    from .pickup_transit import defaults
    offset=d['seating_offset_m']
    if offset is None:offset=0. if taught else defaults().get('seating_offsets_m',{}).get(d['holder'],0.)
    seated[:3,3]-=axis*offset
    top=seated.copy();top[:3,3]-=axis*d['clearance_m']
    bottom=top.copy();bottom[:3,3]+=axis*d['insertion_m']
    return top,bottom


def drop_pose(root,holder):
    """Return to this holder's canonical pickup approach, with its tuning."""
    return poses(root,normalize_pickup(dict(holder=holder)))[0]


def insertion_axis(top,bottom):
    axis=bottom[:3,3]-top[:3,3];length=float(np.linalg.norm(axis))
    if not math.isfinite(length) or length<1e-8:raise ValueError('Empty pickup insertion corridor')
    return axis/length


def qualified(path,model,settings,force_profile):
    import json,hashlib
    from pathlib import Path
    data=json.loads(Path(path).read_text())
    if data.get('schema_version')!=1 or data.get('hardware_qualified') is not True or data.get('empty_and_loaded_collision_states_verified') is not True:raise ValueError('Physical pickup needs reviewed installed rack/tool collision calibration; use mock preview first')
    if data.get('model_sha256')!=hashlib.sha256(model.encode()).hexdigest():raise ValueError('Pickup qualification does not match the live calibrated model')
    from .rack_teaching import revision
    if data.get('rack_teaching_revision','absent')!=revision():raise ValueError('Pickup qualification predates the saved rack teaching; review the installed taught path')
    if settings['stop_on_contact'] and (data.get('contact_stop_distance_verified') is not True or force_profile.get('hardware_qualified') is not True):raise ValueError('Physical seating stop needs qualified force thresholds and measured stopping distance')
    if settings.get('calibration_cycles') and data.get('seating_probe_qualified') is not True:raise ValueError('Physical seating probes need qualified corridor/repeatability settings')
    if settings.get('post_grip_check') and data.get('axial_support_verified') is not True:raise ValueError('Post-grip loading check needs verified rack/reference axial support')
    for key in ('insertion','speed'):
        limit=data.get('maximum_'+key+('_m_s' if key=='speed' else '_m'))
        requested=settings[key+('_m_s' if key=='speed' else '_m')]
        if type(limit) not in (int,float) or not math.isfinite(limit) or limit<=0 or requested>limit:raise ValueError('Pickup exceeds qualified '+key+' limit')
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()
