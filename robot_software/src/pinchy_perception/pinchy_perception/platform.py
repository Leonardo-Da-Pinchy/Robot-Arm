"""Measured pixel corners + configured tag layout -> camera/platform pose."""
import hashlib,json,math
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

# AprilRobotics/apriltag_pose.c object-point order, matching pyapriltags corners.
CORNERS=np.array([[-1.,1.,0.],[1.,1.,0.],[1.,-1.,0.],[-1.,-1.,0.]])


def vector(value,size,label):
    value=np.asarray(value,dtype=float)
    if value.shape!=(size,) or not np.isfinite(value).all():raise ValueError('Invalid '+label)
    return value


def rectangular_tags(size,tag_size,inset,ids,face_insets=None):
    width,depth,height=vector(size,3,'platform dimensions')
    if min(width,depth,height)<=0 or not math.isfinite(inset) or inset<0:raise ValueError('Invalid platform dimensions/inset')
    if not 0<tag_size<=min(height,(min(width,depth)-2*inset)/2):raise ValueError('Tags do not fit on platform faces')
    names=['NNE','NNW','ENE','ESE','WNW','WSW','SSE','SSW']
    if not isinstance(ids,dict) or set(ids)!=set(names):raise ValueError('Configure all eight cardinal tag slots; unknown IDs use null')
    known=[i for i in ids.values() if i is not None]
    if any(type(i)!=int or not 0<=i<587 for i in known) or len(set(known))!=len(known):raise ValueError('Unique known tag36h11 IDs required')
    face_insets=face_insets or {}
    if not isinstance(face_insets,dict) or set(face_insets)-{'north','east','west','south'}:raise ValueError('Invalid face inset keys')
    margins={face:float(face_insets.get(face,inset)) for face in ['north','east','west','south']}
    for face,value in margins.items():
        length=width if face in ('north','south') else depth
        if not math.isfinite(value) or value<0 or 2*tag_size+2*value>length:raise ValueError('Invalid '+face+' tag edge inset')
    n=width/2-tag_size/2-margins['north'];s=width/2-tag_size/2-margins['south']
    e=depth/2-tag_size/2-margins['east'];w=depth/2-tag_size/2-margins['west'];z=-height/2
    positions=[[n,depth/2,z],[-n,depth/2,z],[width/2,e,z],[width/2,-e,z],
               [-width/2,w,z],[-width/2,-w,z],[s,-depth/2,z],[-s,-depth/2,z]]
    # +X east, +Y north, +Z up. Tag +X printed right, +Y down, +Z inward.
    yaws=[180.,180.,90.,90.,-90.,-90.,0.,0.]
    return [dict(id=ids[name],slot=name,size_m=tag_size,xyz_m=p,rpy_deg=[-90.,0.,yaw])
            for name,p,yaw in zip(names,positions,yaws) if ids[name] is not None]



class Layout:
    def __init__(self,data):
        if not isinstance(data,dict) or data.get('schema_version')!=1:raise ValueError('Unsupported platform layout')
        self.data=data
        if data.get('family')!='tag36h11':raise ValueError('This detector requires tag36h11')
        self.platform_id=data.get('platform_id','drawing_platform')
        if not isinstance(self.platform_id,str) or not self.platform_id:raise ValueError('Platform ID required')
        self.verified=data.get('layout_verified') is True;self.mock_only=data.get('mock_only') is True
        self.tags={}
        records=data.get('tags')
        if records is None:
            recipe=data['rectangular_8'];records=rectangular_tags(recipe['size_m'],recipe['tag_size_m'],recipe['edge_inset_m'],recipe['ids'],recipe.get('face_edge_insets_m'))
        if not isinstance(records,list) or not 1<=len(records)<=32:raise ValueError('Configure 1–32 platform tags')
        for row in records:
            tag_id=row['id'];size=row['size_m']
            if type(tag_id)!=int or not 0<=tag_id<587 or tag_id in self.tags:raise ValueError('Invalid/duplicate tag ID')
            if isinstance(size,bool) or not isinstance(size,(int,float)) or not math.isfinite(size) or not .005<=size<=.3:raise ValueError('Invalid black-square tag size')
            transform=np.eye(4);transform[:3,3]=vector(row['xyz_m'],3,'tag center')
            transform[:3,:3]=Rotation.from_euler('xyz',vector(row['rpy_deg'],3,'tag orientation'),degrees=True).as_matrix()
            self.tags[tag_id]=dict(transform=transform,size_m=float(size),corners=(CORNERS*size/2)@transform[:3,:3].T+transform[:3,3])
        quality=data.get('quality',{})
        self.minimum=int(quality.get('minimum_visible_tags',2))
        if not 1<=self.minimum<=len(self.tags):raise ValueError('Invalid minimum visible tag count')
        self.margin=float(quality.get('minimum_decision_margin',30.))
        self.max_error=float(quality.get('maximum_corner_error_px',3.))
        self.max_rms=float(quality.get('maximum_reprojection_rms_px',2.))
        self.ambiguity=float(quality.get('ambiguity_error_gap_px',.25))
        self.max_age=float(quality.get('maximum_age_s',.25))
        if not all(math.isfinite(v) and v>0 for v in [self.max_error,self.max_rms,self.max_age]) or not math.isfinite(self.margin) or self.margin<0 or not math.isfinite(self.ambiguity) or self.ambiguity<0:raise ValueError('Invalid quality thresholds')
        if 'visual' in data:
            visual=data['visual']
            if not isinstance(visual,dict) or not isinstance(visual.get('mesh_resource'),str) or not visual['mesh_resource'].startswith('package://'):raise ValueError('Invalid platform visualization resource')
            scale=visual.get('scale')
            if isinstance(scale,bool) or not isinstance(scale,(int,float)) or not math.isfinite(scale) or not 0<scale<=1:raise ValueError('Invalid mesh scale')
            vector(visual.get('xyz_m'),3,'mesh offset');vector(visual.get('rpy_deg'),3,'mesh orientation')
        self.signature=hashlib.sha256(json.dumps(data,sort_keys=True,allow_nan=False).encode()).hexdigest()

    @classmethod
    def load(cls,path):return cls(yaml.safe_load(Path(path).read_text()))


def estimate(layout,observations,camera_matrix):
    """Joint board PnP with tag-level outlier rejection and ambiguity rejection."""
    matrix=np.asarray(camera_matrix,float)
    if matrix.shape!=(3,3) or not np.isfinite(matrix).all() or matrix[0,0]<=0 or matrix[1,1]<=0:raise ValueError('Invalid RGB intrinsics')
    accepted={};rejected=[]
    for obs in observations:
        tag_id=obs['id']
        if tag_id not in layout.tags:continue
        if tag_id in accepted:raise ValueError('Duplicate visible platform tag ID')
        corners=np.asarray(obs['corners'],float)
        if obs.get('hamming',0)!=0 or not math.isfinite(obs.get('decision_margin',0)) or obs.get('decision_margin',0)<layout.margin:
            rejected.append(tag_id);continue
        if corners.shape!=(4,2) or not np.isfinite(corners).all() or abs(cv2.contourArea(corners.astype(np.float32)))<4:
            rejected.append(tag_id);continue
        accepted[tag_id]=corners
    if len(accepted)<layout.minimum:raise ValueError(f'Need {layout.minimum} reliable configured tags; found {len(accepted)}')
    ids=list(accepted)
    objects=np.vstack([layout.tags[i]['corners'] for i in ids]).astype(np.float64)
    images=np.vstack([accepted[i] for i in ids]).astype(np.float64)
    def candidates(points,pixels):
        planar=np.linalg.svd(points-points.mean(0),compute_uv=False)[-1]<1e-7
        flag=cv2.SOLVEPNP_IPPE if planar else cv2.SOLVEPNP_SQPNP
        result=cv2.solvePnPGeneric(points,pixels,matrix,np.zeros(5),flags=flag)
        return list(zip(result[1],result[2])) if result[0] else []
    options=candidates(objects,images)
    # If any configured detection is an outlier, RANSAC proposes a tag subset.
    ok,rv,tv,inliers=cv2.solvePnPRansac(objects,images,matrix,np.zeros(5),iterationsCount=100,
        reprojectionError=layout.max_error,confidence=.99,flags=cv2.SOLVEPNP_EPNP)
    if ok and inliers is not None:
        counts=np.bincount(np.asarray(inliers).ravel()//4,minlength=len(ids));keep=np.flatnonzero(counts>=3)
        if layout.minimum<=len(keep)<len(ids):
            indexes=np.concatenate([np.arange(i*4,i*4+4) for i in keep]);options+=candidates(objects[indexes],images[indexes])
    ranked=[]
    for rv,tv in options:
        rotation=cv2.Rodrigues(rv)[0];translation=np.asarray(tv).reshape(3)
        if not np.isfinite(rotation).all() or not np.isfinite(translation).all():continue
        transformed=objects@rotation.T+translation
        if np.min(transformed[:,2])<=.005:continue
        projected=cv2.projectPoints(objects,rv,tv,matrix,np.zeros(5))[0].reshape(-1,2)
        errors=np.linalg.norm(projected-images,axis=1).reshape(-1,4)
        keep=np.flatnonzero(np.max(errors,axis=1)<=layout.max_error)
        if len(keep)<layout.minimum:continue
        selected=np.concatenate([np.arange(i*4,i*4+4) for i in keep])
        # Refine only on complete accepted tags, never a handful of arbitrary corners.
        refined_r,refined_t=cv2.solvePnPRefineLM(objects[selected],images[selected],matrix,np.zeros(5),rv.copy(),tv.copy())
        rotation=cv2.Rodrigues(refined_r)[0];translation=np.asarray(refined_t).reshape(3)
        if np.min((objects@rotation.T+translation)[:,2])<=.005:continue
        pixels=cv2.projectPoints(objects[selected],refined_r,refined_t,matrix,np.zeros(5))[0].reshape(-1,2)
        residual=np.linalg.norm(pixels-images[selected],axis=1);rms=float(np.sqrt(np.mean(residual**2)))
        if max(residual)>layout.max_error or rms>layout.max_rms:continue
        transform=np.eye(4);transform[:3,:3]=rotation;transform[:3,3]=translation
        ranked.append(dict(transform=transform,ids=[ids[i] for i in keep],rms_px=rms,max_error_px=float(max(residual))))
    if not ranked:raise ValueError('Platform pose failed reprojection/depth checks')
    ranked.sort(key=lambda p:(-len(p['ids']),p['rms_px']));best=ranked[0]
    for other in ranked[1:]:
        if len(other['ids'])!=len(best['ids']):continue
        angle=Rotation.from_matrix(other['transform'][:3,:3].T@best['transform'][:3,:3]).magnitude()
        if angle>math.radians(10) and abs(other['rms_px']-best['rms_px'])<layout.ambiguity:
            raise ValueError('Ambiguous platform pose; improve tag visibility/view angle')
    best['rejected_ids']=sorted(set(ids)-set(best['ids'])|set(rejected));return best
