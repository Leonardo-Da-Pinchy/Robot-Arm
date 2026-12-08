#!/usr/bin/python3
"""Re-sign references only for an exact relocation of the two pen shapes.

No kinematic, rigid collision, joint-bound, zero or measurement changes allowed.
"""
import copy,json,time,xml.etree.ElementTree as ET
from pathlib import Path
from table_limit_compatibility import calibrated
from pinchy_motion.table_plane import model_signature,validate
ROOT=Path(__file__).resolve().parents[1]
NAMES=('standard_sharpie_body','standard_sharpie_tail_envelope')

def verify(before,after):
    a,b=ET.fromstring(before),ET.fromstring(after)
    definition=b.find('pinchy_payload')
    if definition is None or definition.get('name')!='pinchy_carried_sharpie' or definition.get('parent')!='pen_holder_link':raise ValueError('Invalid payload relocation')
    def canonical(root):return ET.canonicalize(ET.tostring(root,encoding='unicode'),strip_text=True)
    for name in NAMES:
        old=a.find(f"link[@name='pen_holder_link']/collision[@name='{name}']");new=definition.find(f"collision[@name='{name}']")
        if old is None or new is None or canonical(old)!=canonical(new):raise ValueError('Payload geometry changed: '+name)
        b.find("link[@name='pen_holder_link']").append(copy.deepcopy(new))
    b.remove(definition)
    if canonical(a)!=canonical(b):raise ValueError('Change outside pen payload relocation')

def migrate(before,after,config,table,rack):
    verify(before,after);old=calibrated(before,config);new=calibrated(after,config);validate(table,old)
    result=copy.deepcopy(table);result['model_signature']=model_signature(new);result['payload_collision_migration']=dict(previous_model_signature=table['model_signature'],shapes_relocated_only=True,measurements_unchanged=True)
    validate(result,new);updated=copy.deepcopy(rack)
    for record in updated['holders'].values():
        if record['model_signature']!=model_signature(old):raise ValueError('Rack capture does not match the prior calibrated model')
        record['model_signature']=model_signature(new);record['payload_collision_migration']=dict(previous_model_signature=model_signature(old),measurements_unchanged=True)
    return result,updated

def main():
    import argparse
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--apply',action='store_true');args=p.parse_args()
    before=(ROOT/'docs/validation/pickup_payload_2026_12_07/model_before.urdf').read_text();after=(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text();config=json.loads((ROOT/'calibration/arm.json').read_text())
    paths=[ROOT/'calibration/table_plane.json',ROOT/'calibration/rack_teaching.json'];original=[json.loads(p.read_text()) for p in paths]
    verify(before,after)
    expected=model_signature(calibrated(after,config))
    if original[0].get('model_signature')==expected and all(r.get('model_signature')==expected for r in original[1]['holders'].values()):
        print(json.dumps(dict(applied=False,already_current=True,signature=expected)));return
    results=migrate(before,after,config,*original)
    if args.apply:
        stamp=str(time.time_ns())
        for path,value in zip(paths,results):
            backup=path.with_name(path.name+'.before-payload-'+stamp+'.bak');backup.write_bytes(path.read_bytes());temporary=path.with_suffix('.payload.tmp');temporary.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n');temporary.replace(path)
    print(json.dumps(dict(applied=args.apply,signature=results[0]['model_signature'],measurements_unchanged=True)))
if __name__=='__main__':main()
