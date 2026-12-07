#!/usr/bin/python3
"""Guarded offline compatibility migration for the December 4 hand's same bare face.

Does not change table samples, fit or runtime signature validation. No hardware I/O.
"""
import argparse,copy,hashlib,json,os
from pathlib import Path
import xml.etree.ElementTree as ET
from migrate_table_for_2026_12_02 import calibrated
from pinchy_motion import table_plane
ROOT=Path(__file__).resolve().parents[1]


def protected(model):
    root=ET.fromstring(model)
    for name in ('pen_holder_link','pen_tip'):
        link=root.find(f"link[@name='{name}']")
        for child in list(link):
            if child.tag in ('visual','collision'):link.remove(child)
    joint=root.find("joint[@name='pen_tip_fixed']")
    if joint.get('type')!='fixed' or joint.find('parent').get('link')!='pen_holder_link' or joint.find('child').get('link')!='pen_tip':raise ValueError('Unexpected TCP reference chain')
    joint.remove(joint.find('origin'))
    return ET.canonicalize(ET.tostring(root,encoding='unicode'),strip_text=True)


def migrate(before,after,config,data,registration):
    if protected(before)!=protected(after):raise ValueError('Protected chain/base/camera/limits/inertias changed; cannot migrate the table')
    if data['contact']['frame']!='pen_holder_link' or data['contact']['xyz_m']!=registration['bare_contact_xyz_m'] or data['contact']['normal']!=registration['bare_contact_normal']:raise ValueError('Bare table-contact datum differs; review/reteach instead of migrating')
    proof=registration['mount_evidence']
    if proof['vertices_per_interface']!=1271 or proof['maximum_symmetric_vertex_error_mm']>1e-4 or proof['frame_assembly_match_max_mm']>1e-4:raise ValueError('Mount registration is not verified')
    old,new=calibrated(before,config),calibrated(after,config);table_plane.validate(data,old)
    result=copy.deepcopy(data);result['model_signature']=table_plane.model_signature(new)
    result['hand_v2_migration']=dict(source='2026-12-04 V2 / Plate 38 / Key 1',previous_model_signature=data['model_signature'],new_model_signature=result['model_signature'],contact_datum_unchanged=True,raw_samples_and_fit_unchanged=True,protected_tree_sha256=hashlib.sha256(protected(before).encode()).hexdigest())
    table_plane.validate(result,new)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--apply',action='store_true');args=parser.parse_args()
    before=(ROOT/'docs/validation/hand_v2_2026_12_05/model_before.urdf').read_text();after=(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text()
    config=json.loads((ROOT/'calibration/arm.json').read_text());registration=json.loads((ROOT/'src/pinchy_description/cad/2026_12_04_hand_v2/registration.json').read_text())
    path=ROOT/'calibration/table_plane.json';data=json.loads(path.read_text());new=calibrated(after,config)
    if data['model_signature']==table_plane.model_signature(new):table_plane.validate(data,new);print('Table profile already matches V2 model');return
    result=migrate(before,after,config,data,registration)
    if args.apply:
        backup=path.with_name('table_plane.before-hand-v2-20261205.json.bak')
        if backup.exists() and backup.read_bytes()!=path.read_bytes():raise ValueError('Refusing to replace a different existing backup')
        backup.write_bytes(path.read_bytes());temp=path.with_suffix('.v2-migration.tmp');temp.write_text(json.dumps(result,indent=2)+'\n');os.replace(temp,path)
    print(json.dumps(dict(applied=args.apply,old_signature=data['model_signature'],new_signature=result['model_signature'],table_z_m=-result['fit']['offset_m'],raw_samples_fit_and_datum_unchanged=True)))


if __name__=='__main__':main()
