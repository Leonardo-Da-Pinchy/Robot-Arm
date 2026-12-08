#!/usr/bin/python3
"""Offline compatibility update for the rack/Sharpie collision correction only.

No transforms, encoders, limits, contact samples or plane fit may change.
"""
import argparse,copy,json,xml.etree.ElementTree as ET
from pathlib import Path
from migrate_table_for_2026_12_02 import calibrated
from pinchy_motion import table_plane
ROOT=Path(__file__).resolve().parents[1]
BEFORE=ROOT/'docs/validation/rack_insertion_2026_12_07/model_before.urdf'

def protected(model):
    root=ET.fromstring(model);holder=root.find("link[@name='pen_holder_link']")
    for item in list(holder):
        if item.tag=='collision' and item.get('name') in ('standard_sharpie_body','standard_sharpie_tail_envelope'):holder.remove(item)
    return ET.canonicalize(ET.tostring(root,encoding='unicode'),strip_text=True)

def migrate(before,after,config,data):
    if protected(before)!=protected(after):raise ValueError('Change outside the two Sharpie collision shapes')
    old=calibrated(before,config);new=calibrated(after,config);table_plane.validate(data,old)
    result=copy.deepcopy(data);result['model_signature']=table_plane.model_signature(new)
    result['pen_collision_migration']=dict(previous_model_signature=data['model_signature'],geometry_only=True,table_samples_fit_zeros_limits_unchanged=True)
    table_plane.validate(result,new);return result

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--apply',action='store_true');args=p.parse_args()
    before=BEFORE.read_text();after=(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text();config=json.loads((ROOT/'calibration/arm.json').read_text());path=ROOT/'calibration/table_plane.json';data=json.loads(path.read_text())
    if data['model_signature']==table_plane.model_signature(calibrated(after,config)):print('Table already matches corrected pen collision');return
    result=migrate(before,after,config,data)
    if args.apply:
        backup=path.with_name('table_plane.before-pen-collision-20261207.json.bak')
        if backup.exists() and backup.read_bytes()!=path.read_bytes():raise ValueError('Refusing to overwrite a different backup')
        backup.write_bytes(path.read_bytes());temporary=path.with_suffix('.pen-migration.tmp');temporary.write_text(json.dumps(result,indent=2)+'\n');temporary.replace(path)
    print(json.dumps(dict(applied=args.apply,measurements_unchanged=True,signature=result['model_signature'])))
if __name__=='__main__':main()
