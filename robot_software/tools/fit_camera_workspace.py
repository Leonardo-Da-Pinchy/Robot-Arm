#!/usr/bin/env python3
"""Fit one rigid RGB camera pose from multiple owner-referenced grid placements.

Offline only: no hardware access. A shared tag separation and surface height
are nuisance parameters; sensor height stays anchored to the existing model.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from pinchy_perception.platform import Layout


def fit(layout, references, initial_camera, max_frames=15):
    if len(references)<3:raise ValueError('At least three physical reference placements are required')
    anchors=np.array([r['corner_base_xy_m'] for r in references],float)
    if anchors.shape!=(len(references),2) or not np.isfinite(anchors).all():raise ValueError('Finite XY reference corners required')
    if np.linalg.svd(anchors-anchors.mean(0),compute_uv=False)[-1]<.03:
        raise ValueError('References must span both workspace directions')
    pair=tuple(references[0].get('pair_ids',[16,17]))
    if not any(set(pair)==set(p) for p in layout.face_pairs):raise ValueError('Reference IDs must share one physical face')
    local=np.vstack([layout.tags[i]['corners'] for i in pair])
    centers=np.array([layout.tags[i]['transform'][:3,3] for i in pair])
    offsets=np.repeat(centers-centers.mean(0),4,axis=0)
    width,depth,_=layout.data['rectangular_8']['size_m']
    corners=np.array([[x,y,0.] for x in (-width/2,width/2) for y in (-depth/2,depth/2)])
    samples=[]
    for index,reference in enumerate(references):
        intr=reference['capture']['intrinsics']
        k=np.array([[intr['fx'],0,intr['cx']],[0,intr['fy'],intr['cy']],[0,0,1.]])
        rotation=Rotation.from_euler('z',reference.get('yaw_deg',90.),degrees=True).as_matrix()
        corner=corners[np.argmin(np.sum((corners@rotation.T)[:,:2],axis=1))]
        center=np.r_[reference['corner_base_xy_m'],0.]-(rotation@corner)
        frames=reference['capture']['frames'];accepted=[]
        for frame in frames:
            tags={t['id']:t for t in frame['tags']}
            if not set(pair)<=set(tags):continue
            if any(tags[i].get('hamming',0)!=0 or tags[i].get('decision_margin',0)<layout.margin for i in pair):continue
            pixels=np.vstack([tags[i]['corners'] for i in pair])
            if pixels.shape!=(8,2) or not np.isfinite(pixels).all():continue
            accepted.append(pixels)
        if len(accepted)<5:raise ValueError('Need five reliable pair observations at '+reference['name'])
        selected=np.linspace(0,len(accepted)-1,min(max_frames,len(accepted)),dtype=int)
        for j in selected:samples.append(dict(reference=index,k=k,pixels=accepted[j],rotation=rotation,center=center))
    camera=np.asarray(initial_camera,float)
    if camera.shape!=(4,4) or not np.isfinite(camera).all():raise ValueError('Initial camera pose required')
    initial_height=.030

    def geometry(parameters):
        r=Rotation.from_rotvec(parameters[:3]).as_matrix()@camera[:3,:3]
        c=camera[:3,3]+np.r_[parameters[3:5],0.]
        height=initial_height+parameters[5]
        points=local+(parameters[6]-1)*offsets
        return r,c,height,points

    def residual(parameters):
        r,c,height,points=geometry(parameters);errors=[]
        for sample in samples:
            world=points@sample['rotation'].T+sample['center']+np.array([0.,0.,height])
            p=(world-c)@r;k=sample['k']
            if np.min(p[:,2])<=.005:return np.full(len(samples)*16,1e6)
            projected=np.column_stack((k[0,0]*p[:,0]/p[:,2]+k[0,2],k[1,1]*p[:,1]/p[:,2]+k[1,2]))
            errors.append((projected-sample['pixels']).ravel())
        return np.concatenate(errors)

    initial=np.array([0.,0.,0.,0.,0.,0.,1.])
    low=np.r_[[np.deg2rad(-5)]*3,[-.04]*2,-.015,.95]
    high=np.r_[[np.deg2rad(5)]*3,[.04]*2,.015,1.05]
    result=least_squares(residual,initial,bounds=(low,high),x_scale=[.02]*3+[.01]*3+[.02],
                         loss='soft_l1',f_scale=.5,max_nfev=300)
    if not result.success:raise ValueError('Camera reference fit did not converge')
    if np.min(np.minimum(result.x-low,high-result.x)/(high-low))<1e-4:
        raise ValueError('Reference fit reached its calibration bounds')
    r,c,height,_=geometry(result.x);pose=np.eye(4);pose[:3,:3]=r;pose[:3,3]=c
    errors=residual(result.x).reshape(len(samples),8,2)
    report=[]
    for i,reference in enumerate(references):
        selected=errors[[j for j,s in enumerate(samples) if s['reference']==i]]
        report.append(dict(name=reference['name'],frames=len(selected),rms_px=float(np.sqrt(np.mean(np.sum(selected**2,axis=2)))),
                           max_corner_error_px=float(np.max(np.linalg.norm(selected,axis=2)))))
    if max(r['rms_px'] for r in report)>layout.max_rms or max(r['max_corner_error_px'] for r in report)>layout.max_error:raise ValueError('Reference fit exceeds reprojection limits: '+json.dumps(report))
    return dict(base_from_color_optical=pose.tolist(),surface_height_m=float(height),
                pair_ids=list(pair),pair_spacing_m=float(np.linalg.norm(centers[0]-centers[1])*result.x[6]),
                rotation_change_deg=(result.x[:3]*180/np.pi).tolist(),camera_xy_change_m=result.x[3:5].tolist(),
                references=report,global_rms_px=float(np.sqrt(np.mean(np.sum(errors**2,axis=2)))),
                initial_global_rms_px=float(np.sqrt(np.mean(residual(initial)**2)*2)),sensor_height_held_fixed=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset',type=Path);parser.add_argument('--layout',type=Path,default=Path('calibration/platform_tags.yaml'))
    parser.add_argument('--out',type=Path,required=True);args=parser.parse_args()
    data=json.loads(args.dataset.read_text());report=fit(Layout.load(args.layout),data['references'],np.array(data['initial_camera']))
    args.out.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))


if __name__=='__main__':main()
