"""Preserve a taught table across operating-limit-only edits; no hardware access.

Zeros/directions, nominal model and contact measurements remain protected.
Uses the same table validation as the ROS application, without importing ROS.
"""
import copy,importlib.util,json,os,tempfile
from datetime import datetime,timezone
from pathlib import Path
import xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('table_geometry_validation',ROOT/'src/pinchy_motion/pinchy_motion/table_plane.py')
geometry=importlib.util.module_from_spec(spec);spec.loader.exec_module(geometry)
LIMITS={'min_tick','max_tick','min_radians','max_radians','max_velocity'}


def calibrated(model,config):
    root=ET.fromstring(model);control=ET.SubElement(root,'ros2_control')
    for name,values in config['joints'].items():
        limit=root.find(f"joint[@name='{name}']/limit")
        if limit is None:raise ValueError('Missing calibrated joint')
        for key,field in [('lower','min_radians'),('upper','max_radians'),('velocity','max_velocity')]:
            if values[field] is None:raise ValueError('Incomplete limits')
            limit.set(key,str(values[field]))
        joint=ET.SubElement(control,'joint',name=name)
        for key in ('zero_tick','direction'):ET.SubElement(joint,'param',name=key).text=str(values[key])
    # The shared signature depends on controller joint order. Preserve model order.
    names=[j.get('name') for j in root.findall("joint[@type='revolute']")]
    control[:]=sorted(control,key=lambda j:names.index(j.get('name')))
    return ET.tostring(root,encoding='unicode')


def migrate(model,old,new,data):
    if set(old['joints'])!=set(new['joints']):raise ValueError('Joint set changed')
    for name in old['joints']:
        a={k:v for k,v in old['joints'][name].items() if k not in LIMITS};b={k:v for k,v in new['joints'][name].items() if k not in LIMITS}
        if a!=b:raise ValueError('Only operating limits may change; zero/direction/configuration changed: '+name)
    before,after=calibrated(model,old),calibrated(model,new);geometry.validate(data,before)
    result=copy.deepcopy(data);result['model_signature']=geometry.model_signature(after)
    if result['model_signature']!=data['model_signature']:
        result.setdefault('operating_limit_migrations',[]).append(dict(at=datetime.now(timezone.utc).isoformat(),reason='Operating limits only; kinematic geometry and encoder references unchanged',previous_model_signature=data['model_signature'],new_model_signature=result['model_signature'],samples_fit_and_contact_unchanged=True))
    geometry.validate(result,after);return result


def save(path,data,expected):
    path=Path(path)
    if path.read_bytes()!=expected:raise ValueError('Table changed concurrently; not overwriting')
    stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ');backup=path.with_name(path.name+'.before-limits-'+stamp+'.bak')
    with backup.open('xb') as f:f.write(expected)
    with tempfile.NamedTemporaryFile('w',dir=path.parent,prefix='.table-limits-',suffix='.tmp',delete=False) as f:
        temporary=Path(f.name);json.dump(data,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
    try:
        if path.read_bytes()!=expected:raise ValueError('Table changed concurrently; not overwriting')
        os.replace(temporary,path)
    finally:
        if temporary.exists():temporary.unlink()
    return backup


def retain_after_save(path,old,new):
    if Path(path).resolve()!=ROOT/'calibration/arm.json':return
    table=ROOT/'calibration/table_plane.json'
    if not table.exists():return
    if any(old['joints'][n].get(k)!=new['joints'][n].get(k) for n in old['joints'] for k in ['zero_tick','direction']):return
    raw=table.read_bytes();data=json.loads(raw);model=(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text()
    if geometry.model_signature(calibrated(model,new))==data['model_signature']:return
    result=migrate(model,old,new,data)
    backup=save(table,result,raw);print('Existing taught table retained for operating-limit change; backup: '+str(backup))
