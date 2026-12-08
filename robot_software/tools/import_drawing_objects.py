#!/usr/bin/env python3
"""Import the owner-supplied December 8 object export without modifying the arm."""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile
import xml.etree.ElementTree as ET
from build_hand_v4_assets import read_stl

ROOT=Path(__file__).resolve().parents[1]
PACKAGE=ROOT/'src/pinchy_description'
NAMES={'platform':('drawing_platform','Platform_v3.stl'),
       'cube':('drawing_cube','Object_Cube.stl'),
       'cylinder':('drawing_cylinder','Object_Cylinder.stl'),
       'plane_45deg':('drawing_plane_45deg','Object_45Deg_Plane.stl'),
       'quarter_pipe':('drawing_quarter_pipe','Object_Quarter_Pipe.stl'),
       'mug':('drawing_mug','Object_Mug.stl')}


def original(path,data):
    if path.exists() and path.read_bytes()!=data:raise ValueError('Refusing to overwrite different imported source: '+str(path))
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_bytes(data)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('source',type=Path);args=parser.parse_args()
    cad=PACKAGE/'cad/2026_12_08_objects';meshes=PACKAGE/'meshes/2026_12_08_objects'
    sources={};generated={};catalog={}
    for name in ('README.txt','drawing_objects_urdf.zip','drawing_objects.png'):
        path=cad/name;data=(args.source/name).read_bytes();original(path,data);sources[str(path.relative_to(PACKAGE))]=hashlib.sha256(data).hexdigest()
    with zipfile.ZipFile(args.source/'drawing_objects_urdf.zip') as archive:
        for key,(robot_name,mesh_name) in NAMES.items():
            data=(args.source/mesh_name).read_bytes();path=meshes/mesh_name;original(path,data)
            sources[str(path.relative_to(PACKAGE))]=hashlib.sha256(data).hexdigest()
            raw=archive.read('drawing_objects_urdf/'+robot_name+'.urdf')
            source_urdf=cad/(robot_name+'.urdf');original(source_urdf,raw);sources[str(source_urdf.relative_to(PACKAGE))]=hashlib.sha256(raw).hexdigest()
            model=ET.fromstring(raw)
            for mesh in model.findall('.//mesh'):
                if Path(mesh.get('filename')).name!=mesh_name:raise ValueError('Unexpected source mesh dependency')
                mesh.set('filename','package://pinchy_description/meshes/2026_12_08_objects/'+mesh_name)
            output=PACKAGE/'urdf/objects_2026_12_08'/(robot_name+'.urdf');output.parent.mkdir(parents=True,exist_ok=True)
            ET.indent(model,space='  ');text='<?xml version="1.0"?>\n'+ET.tostring(model,encoding='unicode')+'\n';output.write_text(text)
            generated[str(output.relative_to(PACKAGE))]=hashlib.sha256(text.encode()).hexdigest()
            points=read_stl(path).reshape(-1,3)
            catalog[key]=dict(mesh_resource='package://pinchy_description/meshes/2026_12_08_objects/'+mesh_name,stl_scale_to_m=.001,
                              source_bounds_mm=[points.min(0).tolist(),points.max(0).tolist()],standalone_urdf=str(output.relative_to(PACKAGE)),
                              source_frame='platform bottom-center' if key=='platform' else 'object seating face center; pegs below Z=0',physical_registration_verified=False)
    (cad/'provenance.json').write_text(json.dumps(dict(source=str(args.source),source_files=sources,generated_files=generated),indent=2)+'\n')
    (PACKAGE/'config/fixtures_2026_12_08.json').write_text(json.dumps(dict(schema_version=1,objects=catalog,source_platform_size_mm=[120,120,35],owner_physical_platform_size_mm=[119.0625,119.0625,31.75],physical_object_registration_verified=False),indent=2)+'\n')
    arm=ET.parse(PACKAGE/'urdf/pinchy_arm.urdf').getroot();wrist=arm.find("joint[@name='wrist_roll']")
    import math
    if wrist.get('type')!='revolute' or any(abs(float(wrist.find('limit').get(k))-math.radians(v))>1e-12 for k,v in [('lower',-200),('upper',200)]):raise ValueError('Mandatory wrist-roll override missing')
    print('Imported six standalone objects; arm URDF untouched, bounded wrist-roll +/-200 degrees verified.')


if __name__=='__main__':main()
