#!/usr/bin/python3
"""Offline, guarded table-profile migration for the base/rack/camera-only import.

No ROS node, serial port, ADC or motor access. Dry-run unless --apply.
Does not relax the runtime signature check or change table measurements.
"""
import argparse,copy,hashlib,json,os
from pathlib import Path
import xml.etree.ElementTree as ET
from pinchy_bringup.control_contract import JOINTS
from pinchy_motion import table_plane
ROOT=Path(__file__).resolve().parents[1]
ALLOWED={'camera_link_fixed','camera_depth_optical_frame_fixed','camera_color_optical_frame_fixed',
         *[f'pen_hole_{i}{suffix}_fixed' for i in range(1,4) for suffix in ('','_tip')]}


def protected(model):
    root=ET.fromstring(model)
    for name in ('base_link','camera_link'):
        link=root.find(f"link[@name='{name}']")
        if link is None:raise ValueError('Missing base/camera link')
        for child in list(link):
            if child.tag in ('visual','collision'):link.remove(child)
    for name in ALLOWED:
        joint=root.find(f"joint[@name='{name}']")
        if joint is None or joint.get('type')!='fixed':raise ValueError('Missing fixed import whitelist joint')
        root.remove(joint)
    return ET.canonicalize(ET.tostring(root,encoding='unicode'),strip_text=True)


def calibrated(model,config):
    root=ET.fromstring(model);control=ET.SubElement(root,'ros2_control')
    if set(config['joints'])!=set(JOINTS):raise ValueError('Expected six saved joints')
    for name in JOINTS:
        values=config['joints'][name];limit=root.find(f"joint[@name='{name}']/limit")
        if not float(limit.get('lower'))<=values['min_radians']<values['max_radians']<=float(limit.get('upper')):raise ValueError('Saved bounds outside model')
        for key,field in [('lower','min_radians'),('upper','max_radians'),('velocity','max_velocity')]:limit.set(key,str(values[field]))
        joint=ET.SubElement(control,'joint',name=name)
        for key in ('zero_tick','direction'):ET.SubElement(joint,'param',name=key).text=str(values[key])
    return ET.tostring(root,encoding='unicode')


def migrate(before,after,config,data):
    if protected(before)!=protected(after):raise ValueError('Import changed protected kinematics, EE, TCP, limits or inertias; cannot migrate')
    old,new=calibrated(before,config),calibrated(after,config)
    table_plane.validate(data,old)
    result=copy.deepcopy(data);result['model_signature']=table_plane.model_signature(new)
    result['assembly_migration']=dict(source='2026-12-02 base/rack/camera whitelist',previous_model_signature=data['model_signature'],new_model_signature=result['model_signature'],protected_tree_sha256=hashlib.sha256(protected(before).encode()).hexdigest(),measurements_unchanged=True)
    table_plane.validate(result,new)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--apply',action='store_true');args=parser.parse_args()
    before=(ROOT/'docs/validation/assembly_2026_12_04/model_before.urdf').read_text()
    after=(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text()
    config=json.loads((ROOT/'calibration/arm.json').read_text());path=ROOT/'calibration/table_plane.json';data=json.loads(path.read_text())
    new=calibrated(after,config)
    if data['model_signature']==table_plane.model_signature(new):
        table_plane.validate(data,new);print('Table profile already matches the current calibrated model');return
    result=migrate(before,after,config,data)
    if args.apply:
        backup=path.with_name('table_plane.before-base-rack-20261204.json.bak')
        if backup.exists() and backup.read_bytes()!=path.read_bytes():raise ValueError('Refusing to replace an existing different migration backup')
        backup.write_bytes(path.read_bytes());temporary=path.with_suffix('.assembly-migration.tmp')
        temporary.write_text(json.dumps(result,indent=2)+'\n');os.replace(temporary,path)
    print(json.dumps(dict(applied=args.apply,old_signature=data['model_signature'],new_signature=result['model_signature'],raw_contacts_and_fit_unchanged=True)))


if __name__=='__main__':main()
