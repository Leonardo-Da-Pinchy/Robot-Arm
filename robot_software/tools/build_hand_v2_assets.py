#!/usr/bin/python3
"""Derive December 4 Plate 38/Key 1 runtime meshes from immutable source STLs.

Offline geometry only. No ROS, cameras, peripheral or motor commands.
"""
import hashlib,json,math,struct
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial.transform import Rotation
PACKAGE=Path(__file__).resolve().parents[1]/'src/pinchy_description'
CAD=PACKAGE/'cad/2026_12_04_hand_v2'


def read_stl(path):
    data=Path(path).read_bytes();count=struct.unpack_from('<I',data,80)[0]
    if len(data)!=84+50*count:raise ValueError('Expected binary STL: '+str(path))
    dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')])
    triangles=np.frombuffer(data,offset=84,count=count,dtype=dtype)['vertices'].astype(float)
    if not np.isfinite(triangles).all():raise ValueError('Nonfinite STL')
    return triangles


def write_stl(path,triangles):
    dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')]);rows=np.zeros(len(triangles),dtype=dtype)
    normal=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0]);norm=np.linalg.norm(normal,axis=1)
    normal[norm>0]/=norm[norm>0,None];rows['normal']=normal;rows['vertices']=triangles
    Path(path).write_bytes(b'Pinchy Dec4 V2 derived mesh; source/provenance in cad/2026_12_04_hand_v2'.ljust(80,b' ')+struct.pack('<I',len(triangles))+rows.tobytes())


def derive():
    manifest=json.loads((CAD/'provenance.json').read_text())
    for path,sha in manifest['files'].items():
        if hashlib.sha256((PACKAGE/path).read_bytes()).hexdigest()!=sha:raise ValueError('Source hash mismatch: '+path)
    old=read_stl(PACKAGE/'meshes/2026_11_24/Hand_Frame.stl').reshape(-1,3)
    frame=read_stl(CAD/'source/parts/Redo_Frame.stl').reshape(-1,3)
    old=np.unique(np.round(old,7),axis=0);frame=np.unique(np.round(frame,7),axis=0)
    old_mount=old[(old[:,0]<10)&(np.abs(old[:,1])>17)]
    new_mount=frame[(frame[:,2]>75)&(np.abs(frame[:,0])>17)]
    # New print Z=85 mm is the same circular wrist datum as old native X=0.
    new_to_old=np.array([[0,0,-1],[1,0,0],[0,-1,0.]])
    registered=new_mount@new_to_old.T+[85,0,0]
    forward=cKDTree(old_mount).query(registered)[0];reverse=cKDTree(registered).query(old_mount)[0]
    if len(old_mount)!=1271 or len(new_mount)!=1271 or max(forward.max(),reverse.max())>1e-4:raise ValueError('Shared wrist mount registration failed')
    assembly=read_stl(CAD/'source/Hand_V2_Assembly.stl');cloud=assembly.reshape(-1,3);tree=cKDTree(cloud)
    frame_error=tree.query(frame+[0,0,2])[0]
    platform=read_stl(CAD/'source/parts/Redo_Platform.stl').reshape(-1,3)
    platform_error=tree.query(platform+[0,0,2])[0]
    if max(frame_error.max(),platform_error.max())>1e-4:raise ValueError('Assembly does not contain the selected Plate 38 frame/platform')
    vertices,indices=np.unique(np.round(cloud,5),axis=0,return_inverse=True);faces=indices.reshape(-1,3)
    edges=np.vstack([faces[:,[0,1]],faces[:,[1,2]],faces[:,[2,0]]])
    graph=coo_matrix((np.ones(len(edges)),(edges[:,0],edges[:,1])),shape=(len(vertices),len(vertices)))
    count,labels=connected_components(graph,directed=False);parts={}
    for number in range(count):
        points=vertices[labels==number];lo,hi=points.min(0),points.max(0)
        if lo[2]<-70:parts['pen']=number
        if abs(lo[2]-4)<1e-5 and abs(hi[2]-8)<1e-5 and hi[1]>-10:parts['assembly_key']=number
    if set(parts)!={'pen','assembly_key'}:raise ValueError('Could not identify assembly pen/key')
    component=labels[faces[:,0]]
    if not np.all(labels[faces]==component[:,None]):raise ValueError('Component extraction lost a face')
    pen=assembly[component==parts['pen']];body=assembly[~np.isin(component,list(parts.values()))]
    tip_z=pen[:,:,2].min();rim=np.unique(pen.reshape(-1,3)[np.abs(pen.reshape(-1,3)[:,2]-tip_z)<1e-5],axis=0)
    tip_assembly=np.r_[rim[:,:2].mean(0),tip_z]
    # The exact shared mount above, with +2 mm assembled frame placement, puts
    # source assembly Z=87 at the wrist axis; the bare exit face is source Z=0.
    rotation=np.array([[0.,-1,0],[0,0,1],[-1,0,0]])
    translation=np.array([0.,-.087,.0188])
    tip_holder=rotation@(tip_assembly*.001)+translation
    tip_rotation=Rotation.from_euler('xyz',[math.pi/2,0,0]).as_matrix()
    localized_pen=(pen-tip_assembly)@(tip_rotation.T@rotation).T
    # Do not assume the undecorated assembly key is the user's selected print.
    # Explicit Key 1 is posed using its matching outer cam contour; this is a
    # nominal CAD snapshot, not a PWM-to-angle calibration. Collision uses its
    # complete rotary envelope, so this nominal angle cannot reduce clearance.
    key=read_stl(CAD/'source/keys/Key_1.stl')
    key_rotation=Rotation.from_euler('xyz',[math.pi,0,-0.23972369420380582]).as_matrix()
    key_translation=np.array([-5.1,-17.78,8.])
    posed_key=key@key_rotation.T+key_translation
    radius=float(np.max(np.linalg.norm(key[:,:,:2],axis=2)))+.01
    runtime=PACKAGE/'meshes/2026_12_04_hand_v2';runtime.mkdir(parents=True,exist_ok=True)
    for name,triangles in [('hand_body.stl',body),('key1_snapshot.stl',posed_key),('sharpie_tip_local.stl',localized_pen)]:write_stl(runtime/name,triangles)
    registration=dict(schema_version=1,source_date='2026-12-04',selection='Plate 38 / Key 1',
        source_assembly_units='mm',parent_frame='pen_holder_link',assembly_xyz_m=translation.tolist(),assembly_rpy_rad=[-math.pi/2,math.pi/2,0.],
        source_tip_center_mm=tip_assembly.tolist(),tip_xyz_m=tip_holder.tolist(),tip_rpy_rad=[math.pi/2,0.,0.],
        bare_contact_xyz_m=translation.tolist(),bare_contact_normal=[0.,-1.,0.],
        key_collision=dict(center_assembly_mm=[-5.1,-17.78,6.],radius_mm=radius,length_mm=4.02,coverage='Full 360 degree rotary envelope of selected Key 1; deliberately conservative, no PWM angle inferred'),
        mount_evidence=dict(vertices_per_interface=1271,maximum_symmetric_vertex_error_mm=float(max(forward.max(),reverse.max())),frame_assembly_match_max_mm=float(frame_error.max()),platform_assembly_match_max_mm=float(platform_error.max()),source_mount_center_assembly_mm=[0.,0.,87.]),
        limitations=['Nominal uncompressed CAD pose; physical nib/compression unmeasured.','Body is the source assembled rest snapshot; compression/jaw contact not physically qualified.','Existing inertias are retained estimates; finished mass/inertias need measurement.','Mini frame is historical analysis only; no December 4 Mini datum supplied.'])
    (CAD/'registration.json').write_text(json.dumps(registration,indent=2)+'\n')
    manifest['generated_files']={str(p.relative_to(PACKAGE)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [*(runtime/name for name in ['hand_body.stl','key1_snapshot.stl','sharpie_tip_local.stl']),CAD/'registration.json']}
    (CAD/'provenance.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(registration,indent=2))


if __name__=='__main__':derive()
