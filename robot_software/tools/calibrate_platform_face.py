#!/usr/bin/env python3
"""Offline registration of one installed tag face to a confirmed platform pose.

No camera/robot commands, TF publication or file application. Writes a fit report.
The referenced body pose must include independently confirmed orientation.
"""
import argparse,copy,json,math
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from pinchy_perception.platform import Layout


def fit_face(data,face,camera,target,capture):
    data=copy.deepcopy(data)
    data.get('face_registration',{}).pop(face,None)
    layout=Layout(data)
    ids=[i for i,t in layout.tags.items() if t['face']==face]
    if len(ids)!=2 or not any(set(ids)==set(p) for p in layout.face_pairs):raise ValueError('Exactly one same-face pair required')
    camera=np.asarray(camera,float);target=np.asarray(target,float)
    for pose in (camera,target):
        if pose.shape!=(4,4) or not np.isfinite(pose).all() or not np.allclose(pose[3],[0,0,0,1],atol=1e-10,rtol=0) or not np.allclose(pose[:3,:3].T@pose[:3,:3],np.eye(3),atol=1e-8,rtol=0) or abs(np.linalg.det(pose[:3,:3])-1)>1e-8:raise ValueError('Rigid reference transforms required')
    local=np.vstack([layout.tags[i]['corners'] for i in ids]);centers=np.array([layout.tags[i]['transform'][:3,3] for i in ids]);offsets=np.repeat(centers-centers.mean(0),4,axis=0)
    intr=capture['intrinsics'];k=np.array([[intr['fx'],0,intr['cx']],[0,intr['fy'],intr['cy']],[0,0,1.]])
    if not np.isfinite(k).all() or min(k[0,0],k[1,1])<=0:raise ValueError('Finite positive intrinsics required')
    samples=[]
    for frame in capture['frames']:
        tags={t['id']:t for t in frame['tags']}
        if not set(ids)<=set(tags) or any(tags[i].get('hamming',0)!=0 or tags[i].get('decision_margin',0)<layout.margin for i in ids):continue
        points=np.vstack([tags[i]['corners'] for i in ids])
        if points.shape!=(8,2) or not np.isfinite(points).all():continue
        samples.append(points)
    if len(samples)<15:raise ValueError('Need 15 reliable stationary pair frames')
    pixels=np.array(samples);camera_from_body=np.linalg.inv(camera)@target
    def residual(p):
        rotation=Rotation.from_euler('z',p[2]).as_matrix()
        body=(local+(p[3]-1)*offsets)@rotation.T+np.r_[p[:2],0.]
        points=body@camera_from_body[:3,:3].T+camera_from_body[:3,3]
        if points[:,2].min()<=.005:return np.full(pixels.size,1e6)
        projected=np.column_stack((k[0,0]*points[:,0]/points[:,2]+k[0,2],k[1,1]*points[:,1]/points[:,2]+k[1,2]))
        return (projected-pixels).ravel()
    lower=[-.015,-.015,-math.radians(10),1-layout.spacing_fraction];upper=[.015,.015,math.radians(10),1+layout.spacing_fraction]
    result=least_squares(residual,[0.,0.,0.,1.],bounds=(lower,upper),x_scale=[.005,.005,.05,.05],loss='soft_l1',f_scale=.5,max_nfev=100)
    if not result.success or np.min(np.minimum(result.x-lower,upper-result.x)/(np.array(upper)-lower))<1e-4:raise ValueError('Face fit did not converge within registration bounds')
    if np.linalg.norm(result.x[:2])>.015:raise ValueError('Face offset exceeds 15 mm')
    errors=np.linalg.norm(residual(result.x).reshape(-1,8,2),axis=2);rms=np.sqrt(np.mean(errors**2,axis=1))
    if np.max(rms)>layout.max_rms or np.max(errors)>layout.max_error:raise ValueError('Face registration failed image checks')
    return dict(face=face,ids=ids,frames=len(samples),registration=dict(xy_m=result.x[:2].tolist(),yaw_deg=float(np.rad2deg(result.x[2]))),
                pair_spacing_m=float(np.linalg.norm(centers[0]-centers[1])*result.x[3]),max_rms_px=float(np.max(rms)),max_corner_error_px=float(np.max(errors)),
                target_base_from_platform=target.tolist(),base_from_color_optical=camera.tolist(),camera_transform_unchanged=True,
                qualification='Single confirmed physical body pose; independent translated validation required')


def fit_face_references(data,face,camera,references):
    """Fit one 3D installed-face datum from multiple confirmed body poses."""
    if len(references)<2:raise ValueError('Two translated body references required')
    positions=np.array([np.asarray(ref['target_base_from_platform'])[:3,3] for ref in references])
    if not np.isfinite(positions).all() or np.max(np.linalg.norm(positions[:,None]-positions[None,:],axis=2))<.05:
        raise ValueError('Body references must span at least 50 mm')
    data=copy.deepcopy(data);data.get('face_registration',{}).pop(face,None);layout=Layout(data)
    ids=[i for i,t in layout.tags.items() if t['face']==face]
    if len(ids)!=2 or not any(set(ids)==set(pair) for pair in layout.face_pairs):raise ValueError('Exactly one same-face pair required')
    camera=np.asarray(camera,float)
    for pose in [camera,*[np.asarray(ref['target_base_from_platform'],float) for ref in references]]:
        if pose.shape!=(4,4) or not np.isfinite(pose).all() or not np.allclose(pose[3],[0,0,0,1],atol=1e-10,rtol=0) or not np.allclose(pose[:3,:3].T@pose[:3,:3],np.eye(3),atol=1e-8,rtol=0) or abs(np.linalg.det(pose[:3,:3])-1)>1e-8:raise ValueError('Rigid reference transforms required')
    local=np.vstack([layout.tags[i]['corners'] for i in ids]);centers=np.array([layout.tags[i]['transform'][:3,3] for i in ids]);offsets=np.repeat(centers-centers.mean(0),4,axis=0)
    samples=[]
    for ref in references:
        intr=ref['capture']['intrinsics'];k=np.array([[intr['fx'],0,intr['cx']],[0,intr['fy'],intr['cy']],[0,0,1.]])
        if not np.isfinite(k).all() or min(k[0,0],k[1,1])<=0:raise ValueError('Finite positive intrinsics required')
        pixels=[]
        for frame in ref['capture']['frames']:
            tags={t['id']:t for t in frame['tags']}
            if not set(ids)<=set(tags) or any(tags[i].get('hamming',0)!=0 or tags[i].get('decision_margin',0)<layout.margin for i in ids):continue
            points=np.vstack([tags[i]['corners'] for i in ids])
            if points.shape==(8,2) and np.isfinite(points).all():pixels.append(points)
        if len(pixels)<15:raise ValueError('Need 15 reliable frames per body reference')
        selected=np.linspace(0,len(pixels)-1,min(20,len(pixels)),dtype=int)
        samples.append((k,np.linalg.inv(camera)@np.asarray(ref['target_base_from_platform']),np.array(pixels)[selected]))
    def residual(p):
        body=(local+(p[6]-1)*offsets)@Rotation.from_euler('xyz',p[3:6]).as_matrix().T+p[:3];errors=[]
        for k,t,pixels in samples:
            points=body@t[:3,:3].T+t[:3,3]
            if points[:,2].min()<=.005:return np.full(sum(p.size for _,_,p in samples),1e6)
            projected=np.column_stack((k[0,0]*points[:,0]/points[:,2]+k[0,2],k[1,1]*points[:,1]/points[:,2]+k[1,2]))
            errors.append((projected-pixels).ravel())
        return np.concatenate(errors)
    low=np.r_[[-.015,-.015,-.004],[-math.radians(10)]*3,1-layout.spacing_fraction]
    high=np.r_[[.015,.015,.004],[math.radians(10)]*3,1+layout.spacing_fraction]
    scales=[.005,.005,.001,.05,.05,.05,.05]
    result=least_squares(residual,[0.,0.,0.,0.,0.,0.,1.],bounds=(low,high),x_scale=scales,loss='soft_l1',f_scale=.5,max_nfev=300)
    if not result.success or np.min(np.minimum(result.x-low,high-result.x)/(high-low))<1e-4 or np.linalg.norm(result.x[:3])>.015:raise ValueError('Face fit did not converge within 3D registration bounds')
    singular=np.linalg.svd(result.jac@np.diag(scales),compute_uv=False)
    if singular[-1]<singular[0]*1e-6:raise ValueError('Insufficient geometry to identify face datum')
    reports=[];start=0;errors=residual(result.x)
    for ref,(_,_,pixels) in zip(references,samples):
        count=pixels.size;err=np.linalg.norm(errors[start:start+count].reshape(-1,8,2),axis=2);start+=count
        report=dict(target_corner_base_xy_m=ref.get('target_corner_base_xy_m'),frames=len(pixels),max_rms_px=float(np.sqrt(np.mean(err**2,axis=1)).max()),max_corner_error_px=float(err.max()))
        if report['max_rms_px']>layout.max_rms or report['max_corner_error_px']>layout.max_error:raise ValueError('3D face registration failed image checks')
        reports.append(report)
    return dict(face=face,ids=ids,registration=dict(xyz_m=result.x[:3].tolist(),rpy_deg=np.rad2deg(result.x[3:6]).tolist()),pair_spacing_m=float(np.linalg.norm(centers[0]-centers[1])*result.x[6]),references=reports,base_from_color_optical=camera.tolist(),camera_transform_unchanged=True,qualification='Multiple body references fitted; independent held-out placement still required')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('reference',type=Path);p.add_argument('--layout',type=Path,default=Path('calibration/platform_tags.yaml'));p.add_argument('--out',type=Path,required=True);a=p.parse_args();r=json.loads(a.reference.read_text());data=Layout.load(a.layout).data;result=(fit_face_references(data,r['face'],r['base_from_color_optical'],r['references']) if 'references' in r else fit_face(data,r['face'],r['base_from_color_optical'],r['target_base_from_platform'],r['capture']));a.out.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))

if __name__=='__main__':main()
