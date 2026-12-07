"""Bounded rack pickup geometry in the shared nominal TCP convention."""
import math,copy
import numpy as np
from .geometry import forward_kinematics
from pinchy_bringup.control_contract import JOINTS


def normalize_pickup(data):
    if not isinstance(data,dict) or set(data)-{'holder','clearance_m','insertion_m','speed_m_s','stop_on_contact','require_contact','hardware_qualified'}:raise ValueError('Invalid pickup settings')
    d=dict(holder='pen_hole_1',clearance_m=.060,insertion_m=.060,speed_m_s=.002,stop_on_contact=True,require_contact=False,hardware_qualified=False);d.update(data)
    if d['holder'] not in ('pen_hole_1','pen_hole_2','pen_hole_3'):raise ValueError('Unknown pen holder')
    for k,lo,hi in [('clearance_m',.05,.15),('insertion_m',.001,.10),('speed_m_s',.0001,.003)]:
        if type(d[k]) not in (int,float) or not math.isfinite(d[k]) or not lo<=d[k]<=hi:raise ValueError('Pickup '+k+' outside bounded range')
    if d['insertion_m']>d['clearance_m']:raise ValueError('Insertion cannot extend the modeled nib below the seated-nib datum')
    for k in ('stop_on_contact','require_contact','hardware_qualified'):
        if type(d[k]) is not bool:raise ValueError('Pickup flags must be booleans')
    if d['require_contact'] and not d['stop_on_contact']:raise ValueError('Required contact needs force stopping enabled')
    # A manifest is untrusted input and cannot qualify physical contact.
    if d['hardware_qualified']:raise ValueError('Hardware qualification belongs in reviewed server configuration, never a job')
    return d


def poses(root,settings):
    """TCP at seated nib + axial clearance; same line/orientation on both legs.

    The modeled pen is retained as a conservative empty-tool envelope. No rack
    collision exclusions or grasp contact exemptions are added.
    """
    d=normalize_pickup(settings)
    seated=forward_kinematics(root,dict.fromkeys(JOINTS,0.),d['holder']+'_tip')
    axis=seated[:3,2]
    if axis[2]>-.999:raise ValueError('Pickup rack axis must point down in base_link')
    top=seated.copy();top[:3,3]-=axis*d['clearance_m']
    bottom=top.copy();bottom[:3,3]+=axis*d['insertion_m']
    return top,bottom


def qualified(path,model,settings,force_profile):
    import json,hashlib
    from pathlib import Path
    data=json.loads(Path(path).read_text())
    if data.get('schema_version')!=1 or data.get('hardware_qualified') is not True or data.get('empty_and_loaded_collision_states_verified') is not True:raise ValueError('Physical pickup needs reviewed installed rack/tool collision calibration; use mock preview first')
    if data.get('model_sha256')!=hashlib.sha256(model.encode()).hexdigest():raise ValueError('Pickup qualification does not match the live calibrated model')
    if settings['stop_on_contact'] and (data.get('contact_stop_distance_verified') is not True or force_profile.get('hardware_qualified') is not True):raise ValueError('Physical seating stop needs qualified force thresholds and measured stopping distance')
    for key in ('insertion','speed'):
        limit=data.get('maximum_'+key+('_m_s' if key=='speed' else '_m'))
        requested=settings[key+('_m_s' if key=='speed' else '_m')]
        if type(limit) not in (int,float) or not math.isfinite(limit) or limit<=0 or requested>limit:raise ValueError('Pickup exceeds qualified '+key+' limit')
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()
