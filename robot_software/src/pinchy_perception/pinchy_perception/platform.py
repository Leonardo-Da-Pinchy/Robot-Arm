"""Measured pixel corners + configured tag layout -> camera/platform pose."""
import hashlib,json,math
from itertools import combinations
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
import yaml

# AprilRobotics/apriltag_pose.c object-point order, matching pyapriltags corners.
CORNERS=np.array([[-1.,1.,0.],[1.,1.,0.],[1.,-1.,0.],[-1.,-1.,0.]])


def vector(value,size,label):
    value=np.asarray(value,dtype=float)
    if value.shape!=(size,) or not np.isfinite(value).all():raise ValueError('Invalid '+label)
    return value


def rectangular_tags(size,tag_size,inset,ids,face_insets=None,slot_insets=None,face_spacings=None):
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
    slot_insets=slot_insets or {}
    if not isinstance(slot_insets,dict) or set(slot_insets)-set(names):raise ValueError('Invalid tag slot inset keys')
    faces=['north','north','east','east','west','west','south','south']
    edges={name:float(slot_insets.get(name,margins[face])) for name,face in zip(names,faces)}
    for first,second in zip(names[::2],names[1::2]):
        length=width if first in ('NNE','SSE') else depth
        if (not all(math.isfinite(edges[n]) and edges[n]>=0 for n in (first,second))
                or edges[first]+edges[second]+2*tag_size>length):raise ValueError('Invalid tag slot edge inset')
    horizontal={name:(width if face in ('north','south') else depth)/2-tag_size/2-edges[name]
                for name,face in zip(names,faces)}
    z=-height/2
    positions=[[horizontal['NNE'],depth/2,z],[-horizontal['NNW'],depth/2,z],
               [width/2,horizontal['ENE'],z],[width/2,-horizontal['ESE'],z],
               [-width/2,horizontal['WNW'],z],[-width/2,-horizontal['WSW'],z],
               [horizontal['SSE'],-depth/2,z],[-horizontal['SSW'],-depth/2,z]]
    face_spacings=face_spacings or {}
    if not isinstance(face_spacings,dict) or set(face_spacings)-set(faces):raise ValueError('Invalid calibrated face spacing keys')
    for face,spacing in face_spacings.items():
        if not isinstance(spacing,(int,float)) or not math.isfinite(spacing) or spacing<tag_size:raise ValueError('Invalid calibrated face spacing')
        indexes=[i for i,f in enumerate(faces) if f==face];a,b=[np.array(positions[i],float) for i in indexes]
        midpoint=(a+b)/2;direction=(a-b)/np.linalg.norm(a-b)
        adjusted=[midpoint+direction*spacing/2,midpoint-direction*spacing/2]
        axis=0 if face in ('north','south') else 1;half=(width if axis==0 else depth)/2
        if any(abs(p[axis])+tag_size/2>half for p in adjusted):raise ValueError('Calibrated face spacing puts tags outside platform')
        for index,p in zip(indexes,adjusted):positions[index]=p.tolist()
    # +X east, +Y north, +Z up. Tag +X printed right, +Y down, +Z inward.
    yaws=[180.,180.,90.,90.,-90.,-90.,0.,0.]
    return [dict(id=ids[name],slot=name,face=face,size_m=tag_size,xyz_m=p,rpy_deg=[-90.,0.,yaw])
            for name,p,yaw,face in zip(names,positions,yaws,faces) if ids[name] is not None]



class Layout:
    def __init__(self,data):
        if not isinstance(data,dict) or data.get('schema_version')!=1:raise ValueError('Unsupported platform layout')
        self.data=data
        if data.get('family')!='tag36h11':raise ValueError('This detector requires tag36h11')
        self.platform_id=data.get('platform_id','drawing_platform')
        if not isinstance(self.platform_id,str) or not self.platform_id:raise ValueError('Platform ID required')
        self.verified=data.get('layout_verified') is True;self.mock_only=data.get('mock_only') is True
        self.tags={};self.bottom_standoff=0.
        records=data.get('tags')
        if records is None:
            recipe=data['rectangular_8'];records=rectangular_tags(recipe['size_m'],recipe['tag_size_m'],recipe['edge_inset_m'],recipe['ids'],recipe.get('face_edge_insets_m'),recipe.get('slot_edge_insets_m'),recipe.get('face_pair_spacing_m'))
            self.bottom_standoff=float(recipe.get('bottom_standoff_m',0.))
            if not math.isfinite(self.bottom_standoff) or self.bottom_standoff<0:raise ValueError('Invalid platform bottom standoff')
        if not isinstance(records,list) or not 1<=len(records)<=32:raise ValueError('Configure 1–32 platform tags')
        for row in records:
            tag_id=row['id'];size=row['size_m']
            if type(tag_id)!=int or not 0<=tag_id<587 or tag_id in self.tags:raise ValueError('Invalid/duplicate tag ID')
            if isinstance(size,bool) or not isinstance(size,(int,float)) or not math.isfinite(size) or not .005<=size<=.3:raise ValueError('Invalid black-square tag size')
            transform=np.eye(4);transform[:3,3]=vector(row['xyz_m'],3,'tag center')
            transform[:3,:3]=Rotation.from_euler('xyz',vector(row['rpy_deg'],3,'tag orientation'),degrees=True).as_matrix()
            self.tags[tag_id]=dict(transform=transform,size_m=float(size),face=row.get('face'),corners=(CORNERS*size/2)@transform[:3,:3].T+transform[:3,3])
        # A face datum registers its installed pair to the physical body. This
        # leaves camera/base TF and every other face unchanged.
        registrations=data.get('face_registration',{})
        if not isinstance(registrations,dict) or set(registrations)-{'north','south','east','west'}:raise ValueError('Invalid face registration keys')
        for face,record in registrations.items():
            if not isinstance(record,dict):raise ValueError('Invalid face registration')
            if 'xyz_m' in record or 'rpy_deg' in record:
                if 'xy_m' in record or 'yaw_deg' in record:raise ValueError('Do not mix planar and 3D face datums')
                offset=vector(record.get('xyz_m'),3,'face datum offset')
                angles=vector(record.get('rpy_deg'),3,'face datum orientation')
                if np.linalg.norm(offset)>.015 or abs(offset[2])>.004 or np.max(np.abs(angles))>10:raise ValueError('3D face datum exceeds 15 mm / 4 mm Z / 10 degrees per axis')
            else:
                xy=vector(record.get('xy_m'),2,'face datum offset');yaw=record.get('yaw_deg')
                if type(yaw) not in (int,float) or not math.isfinite(yaw) or abs(yaw)>10 or np.linalg.norm(xy)>.015:raise ValueError('Face datum exceeds 10 degrees / 15 mm')
                offset=np.r_[xy,0.];angles=[0.,0.,yaw]
            correction=np.eye(4);correction[:3,:3]=Rotation.from_euler('xyz',angles,degrees=True).as_matrix();correction[:3,3]=offset
            members=[tag for tag in self.tags.values() if tag['face']==face]
            if len(members)!=2:raise ValueError('Face datum requires exactly one configured pair')
            for tag in members:
                tag['transform']=correction@tag['transform']
                tag['corners']=(CORNERS*tag['size_m']/2)@tag['transform'][:3,:3].T+tag['transform'][:3,3]
        # Use physical planes, not adjacent IDs or printed tag rotation. Explicit
        # layouts work too: tag-local +Z normals and plane offsets must agree.
        self.face_pairs=[]
        for a,b in combinations(self.tags,2):
            first,second=self.tags[a]['transform'],self.tags[b]['transform']
            normal=first[:3,2]
            if (np.allclose(normal,second[:3,2],atol=1e-6,rtol=0)
                    and abs(normal@(second[:3,3]-first[:3,3]))<1e-6):
                self.face_pairs.append((a,b))
        quality=data.get('quality',{})
        self.minimum=int(quality.get('minimum_visible_tags',2))
        if self.minimum!=2 or self.minimum>len(self.tags):raise ValueError('Same-face platform estimation requires minimum_visible_tags: 2')
        self.margin=float(quality.get('minimum_decision_margin',30.))
        self.max_error=float(quality.get('maximum_corner_error_px',3.))
        self.max_rms=float(quality.get('maximum_reprojection_rms_px',2.))
        self.ambiguity=float(quality.get('ambiguity_error_gap_px',.25))
        self.max_age=float(quality.get('maximum_age_s',.25))
        self.refine_spacing=quality.get('refine_pair_spacing',False)
        if type(self.refine_spacing)!=bool:raise ValueError('refine_pair_spacing must be boolean')
        fixed=quality.get('fixed_pair_spacing_faces',[])
        if not isinstance(fixed,list) or len(set(fixed))!=len(fixed) or any(face not in ('north','south','east','west') for face in fixed):raise ValueError('Invalid fixed pair-spacing faces')
        self.fixed_spacing_faces=set(fixed)
        self.spacing_fraction=float(quality.get('maximum_pair_spacing_change_fraction',.1))
        if not math.isfinite(self.spacing_fraction) or not 0<self.spacing_fraction<=.2:raise ValueError('Pair-spacing adjustment must be within 0–20 percent')
        if not all(math.isfinite(v) and v>0 for v in [self.max_error,self.max_rms,self.max_age]) or not math.isfinite(self.margin) or self.margin<0 or not math.isfinite(self.ambiguity) or self.ambiguity<0:raise ValueError('Invalid quality thresholds')
        self.fixed_base_rotation=None;self.fixed_base_rotations=[];self.free_yaw=False;self.preserve_position_m=0.
        constraint=data.get('orientation_constraint')
        if constraint is not None:
            if (not isinstance(constraint,dict) or type(constraint.get('enabled'))!=bool
                    or constraint.get('frame')!='base_link'):raise ValueError('Orientation constraint requires enabled boolean and base_link frame')
            mode=constraint.get('mode','fixed')
            if mode not in ('fixed','planar_yaw'):raise ValueError('Unknown platform orientation constraint mode')
            self.free_yaw=constraint['enabled'] and mode=='planar_yaw'
            self.preserve_position_m=float(constraint.get('preserve_position_within_m',0.))
            if not math.isfinite(self.preserve_position_m) or not 0<=self.preserve_position_m<=.002:raise ValueError('Position preservation must be within 0–2 mm')
            rotation=Rotation.from_euler('xyz',vector(constraint.get('rpy_deg'),3,'fixed platform orientation'),degrees=True).as_matrix()
            if self.free_yaw and not np.allclose(rotation,np.eye(3),atol=1e-8,rtol=0):raise ValueError('Planar yaw requires level base orientation')
            offsets=constraint.get('yaw_offsets_deg',[0.])
            if (not isinstance(offsets,list) or not 1<=len(offsets)<=4
                    or any(type(x) not in (int,float) or not math.isfinite(x) for x in offsets)):
                raise ValueError('Configure 1–4 finite constrained yaw offsets')
            if constraint['enabled']:
                self.fixed_base_rotations=[Rotation.from_euler('z',offset,degrees=True).as_matrix()@rotation for offset in offsets]
                self.fixed_base_rotation=self.fixed_base_rotations[0]
        self.fixed_height_m=None
        plane=data.get('position_constraint')
        if plane is not None:
            if not isinstance(plane,dict) or type(plane.get('enabled'))!=bool or plane.get('frame')!='base_link':raise ValueError('Position constraint requires enabled boolean and base_link')
            height=plane.get('height_m')
            if type(height) not in (int,float) or not math.isfinite(height):raise ValueError('Finite tracking-plane height required')
            if plane['enabled']:
                if self.fixed_base_rotation is None:raise ValueError('Planar tracking requires constrained orientation')
                self.fixed_height_m=float(height)
        if self.free_yaw and self.fixed_height_m is None:raise ValueError('Planar yaw tracking requires a tracking plane')
        if 'visual' in data:
            visual=data['visual']
            if not isinstance(visual,dict) or not isinstance(visual.get('mesh_resource'),str) or not visual['mesh_resource'].startswith('package://'):raise ValueError('Invalid platform visualization resource')
            scale=visual.get('scale');scale=vector([scale]*3 if type(scale) in (int,float) else scale,3,'mesh scale')
            if np.any(scale<=0) or np.any(scale>1):raise ValueError('Invalid mesh scale')
            vector(visual.get('xyz_m'),3,'mesh offset');vector(visual.get('rpy_deg'),3,'mesh orientation')
        self.signature=hashlib.sha256(json.dumps(data,sort_keys=True,allow_nan=False).encode()).hexdigest()

    def refine_spacing_for(self,ids):
        return self.refine_spacing and not any(self.tags[i]['face'] in self.fixed_spacing_faces for i in ids)

    @classmethod
    def load(cls,path):return cls(yaml.safe_load(Path(path).read_text()))


def estimate(layout,observations,camera_matrix,preferred_ids=None,fixed_rotation=None,translation_plane=None):
    """Detect freely, but fit exactly one same-face pair; retain a valid pair."""
    matrix=np.asarray(camera_matrix,float)
    if matrix.shape!=(3,3) or not np.isfinite(matrix).all() or matrix[0,0]<=0 or matrix[1,1]<=0:raise ValueError('Invalid RGB intrinsics')
    if layout.fixed_base_rotation is not None and fixed_rotation is None:raise ValueError('Fixed platform orientation requires camera/base TF')
    if layout.fixed_height_m is not None and translation_plane is None:raise ValueError('Tracking plane requires camera/base TF')
    if translation_plane is not None:
        origin=np.asarray(translation_plane.get('origin'),float);basis=np.asarray(translation_plane.get('basis'),float)
        if (fixed_rotation is None or origin.shape!=(3,) or basis.shape!=(3,2)
                or not np.isfinite(origin).all() or not np.isfinite(basis).all()
                or not np.allclose(basis.T@basis,np.eye(2),atol=1e-8)):raise ValueError('Invalid camera-frame tracking plane')
    rotations=[None]
    if fixed_rotation is not None:
        fixed_rotation=np.asarray(fixed_rotation,float)
        if fixed_rotation.shape==(3,3):fixed_rotation=fixed_rotation[None,:,:]
        if fixed_rotation.ndim!=3 or fixed_rotation.shape[1:]!=(3,3) or not 1<=len(fixed_rotation)<=4:raise ValueError('Invalid constrained camera/platform rotation')
        rotations=list(fixed_rotation)
        for r in rotations:
            if (not np.isfinite(r).all() or not np.allclose(r.T@r,np.eye(3),atol=1e-8)
                    or abs(np.linalg.det(r)-1)>1e-8):raise ValueError('Invalid constrained camera/platform rotation')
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
    pairs=[pair for pair in layout.face_pairs if all(tag_id in accepted for tag_id in pair)]
    if not pairs:raise ValueError('Need two reliable tags on the same platform face')
    # Largest projected tag area favors a useful view. A previously selected
    # pair is tried first and retained while it still passes every pose check.
    preferred=set(preferred_ids or [])
    pairs.sort(key=lambda pair:(set(pair)!=preferred,
        -sum(abs(cv2.contourArea(accepted[i].astype(np.float32))) for i in pair),pair))
    failures=[]
    for pair in pairs:
        solutions=[]
        for rotation in (rotations[:1] if layout.free_yaw else rotations):
            try:solutions.append(_estimate_pair(layout,{i:accepted[i] for i in pair},matrix,rotation,translation_plane))
            except (ValueError,cv2.error) as error:failures.append(str(error))
        if not solutions:continue
        solutions.sort(key=lambda result:result['rms_px']);best=solutions[0]
        if any(Rotation.from_matrix(other['transform'][:3,:3].T@best['transform'][:3,:3]).magnitude()>math.radians(10)
               and abs(other['rms_px']-best['rms_px'])<layout.ambiguity for other in solutions[1:]):
            failures.append('Ambiguous constrained platform orientation');continue
        best['rejected_ids']=sorted(set(rejected))
        best['unused_ids']=sorted(set(accepted)-set(pair))
        faces=[layout.tags[i]['face'] for i in pair]
        best['face']=faces[0] if faces[0]==faces[1] else None
        return best
    raise ValueError('No same-face pair passed pose checks: '+'; '.join(failures))


def _estimate_pair(layout,accepted,matrix,fixed_rotation=None,translation_plane=None):
    """Joint PnP and ambiguity checks scoped to exactly one physical face pair."""
    if layout.free_yaw:return _estimate_yaw_pair(layout,accepted,matrix,translation_plane)
    if fixed_rotation is not None:return _estimate_fixed_pair(layout,accepted,matrix,fixed_rotation,translation_plane)
    ids=list(accepted);refine_spacing=layout.refine_spacing_for(ids)
    objects=np.vstack([layout.tags[i]['corners'] for i in ids]).astype(np.float64)
    images=np.vstack([accepted[i] for i in ids]).astype(np.float64)
    centers=np.array([layout.tags[i]['transform'][:3,3] for i in ids])
    offsets=np.repeat(centers-centers.mean(0),4,axis=0)
    nominal_spacing=float(np.linalg.norm(centers[0]-centers[1]))
    def candidates(points,pixels):
        planar=np.linalg.svd(points-points.mean(0),compute_uv=False)[-1]<1e-7
        flag=cv2.SOLVEPNP_IPPE if planar else cv2.SOLVEPNP_SQPNP
        result=cv2.solvePnPGeneric(points,pixels,matrix,np.zeros(5),flags=flag)
        return list(zip(result[1],result[2])) if result[0] else []
    options=candidates(objects,images)
    ranked=[]
    for rv,tv in options:
        if not np.isfinite(rv).all() or not np.isfinite(tv).all():continue
        fitted_objects=objects;spacing_scale=1.
        if refine_spacing:
            # Only the gap between tag centers is uncertain. Preserve each
            # owner's known-size square, its plane/print rotation and the pair
            # midpoint. Fitting pose and spacing together avoids explaining a
            # nominal spacing error as a range-dependent rotation.
            def residual(parameters):
                points=objects+(parameters[6]-1)*offsets
                pixels=cv2.projectPoints(points,parameters[:3],parameters[3:6],matrix,np.zeros(5))[0].reshape(-1,2)
                return (pixels-images).ravel()
            initial=np.r_[rv.ravel(),tv.ravel(),1.]
            limit=layout.spacing_fraction
            fitted=least_squares(residual,initial,
                bounds=(np.r_[[-np.inf]*6,1-limit],np.r_[[np.inf]*6,1+limit]),
                x_scale='jac',max_nfev=100)
            if not fitted.success or abs(fitted.x[6]-1)>=limit*(1-1e-4):continue
            rv=fitted.x[:3].reshape(3,1);tv=fitted.x[3:6].reshape(3,1)
            spacing_scale=float(fitted.x[6]);fitted_objects=objects+(spacing_scale-1)*offsets
        rotation=cv2.Rodrigues(rv)[0];translation=np.asarray(tv).reshape(3)
        if not np.isfinite(rotation).all() or not np.isfinite(translation).all():continue
        transformed=fitted_objects@rotation.T+translation
        if np.min(transformed[:,2])<=.005:continue
        projected=cv2.projectPoints(fitted_objects,rv,tv,matrix,np.zeros(5))[0].reshape(-1,2)
        errors=np.linalg.norm(projected-images,axis=1).reshape(-1,4)
        keep=np.flatnonzero(np.max(errors,axis=1)<=layout.max_error)
        if len(keep)<layout.minimum:continue
        selected=np.concatenate([np.arange(i*4,i*4+4) for i in keep])
        # Refine only on complete accepted tags, never a handful of arbitrary corners.
        refined_r,refined_t=cv2.solvePnPRefineLM(fitted_objects[selected],images[selected],matrix,np.zeros(5),rv.copy(),tv.copy())
        rotation=cv2.Rodrigues(refined_r)[0]
        translation=np.asarray(refined_t).reshape(3)
        if np.min((fitted_objects@rotation.T+translation)[:,2])<=.005:continue
        pixels=cv2.projectPoints(fitted_objects[selected],refined_r,refined_t,matrix,np.zeros(5))[0].reshape(-1,2)
        residual=np.linalg.norm(pixels-images[selected],axis=1);rms=float(np.sqrt(np.mean(residual**2)))
        if max(residual)>layout.max_error or rms>layout.max_rms:continue
        transform=np.eye(4);transform[:3,:3]=rotation;transform[:3,3]=translation
        ranked.append(dict(transform=transform,ids=[ids[i] for i in keep],rms_px=rms,max_error_px=float(max(residual)),
            pair_spacing_refined=refine_spacing,nominal_pair_spacing_m=nominal_spacing,
            fitted_pair_spacing_m=nominal_spacing*spacing_scale))
    if not ranked:raise ValueError('Platform pose failed reprojection/depth checks')
    ranked.sort(key=lambda p:(-len(p['ids']),p['rms_px']));best=ranked[0]
    for other in ranked[1:]:
        if len(other['ids'])!=len(best['ids']):continue
        angle=Rotation.from_matrix(other['transform'][:3,:3].T@best['transform'][:3,:3]).magnitude()
        if angle>math.radians(10) and abs(other['rms_px']-best['rms_px'])<layout.ambiguity:
            raise ValueError('Ambiguous platform pose; improve tag visibility/view angle')
    return best


def _estimate_yaw_pair(layout,accepted,matrix,plane):
    """Seed planar yaw from rays at known corner heights, then fit pixels.

    Body roll/pitch and height are known. Each decoded corner therefore lies
    on its own known horizontal plane even if the installed face is tilted.
    Ray intersections provide a unique XY correspondence, avoiding the two
    unconstrained planar-PnP branches and their redundant nonlinear searches.
    """
    objects=np.vstack([layout.tags[i]['corners'] for i in accepted]).astype(np.float64)
    images=np.vstack(list(accepted.values())).astype(np.float64)
    basis=np.asarray(plane['basis']);axis=np.cross(basis[:,0],basis[:,1])
    camera_from_base=np.column_stack((basis,axis));origin=np.asarray(plane['origin'])
    rays=np.column_stack(((images[:,0]-matrix[0,2])/matrix[0,0],(images[:,1]-matrix[1,2])/matrix[1,1],np.ones(len(images))))
    denominator=rays@axis
    if np.any(np.abs(denominator)<1e-8):raise ValueError('Platform corner rays are parallel to tracking height')
    depths=(origin@axis+objects[:,2])/denominator
    if not np.isfinite(depths).all() or depths.min()<=.005:raise ValueError('Platform corner heights have invalid ray depths')
    world_xy=(rays*depths[:,None]-origin)@basis
    source=objects[:,:2]-objects[:,:2].mean(0);target=world_xy-world_xy.mean(0)
    dot=float(np.sum(source*target));cross=float(np.sum(source[:,0]*target[:,1]-source[:,1]*target[:,0]))
    if math.hypot(dot,cross)<1e-10:raise ValueError('Platform yaw is unobservable from corner geometry')
    yaw=math.atan2(cross,dot)
    rotation=camera_from_base@Rotation.from_euler('z',yaw).as_matrix()
    best=_estimate_fixed_pair(layout,accepted,matrix,rotation,plane,yaw_axis=axis)
    best['position_preserved']=False
    if layout.preserve_position_m:
        # Retain the trusted pre-yaw translation if the original grid model
        # and the measured-yaw model are indistinguishable at image quality.
        # Never force a rotated platform through an incompatible grid pose.
        measured=camera_from_base.T@best['transform'][:3,:3]
        yaw=math.atan2(measured[1,0],measured[0,0])
        grid_yaw=round(yaw/(math.pi/2))*(math.pi/2)
        grid_rotation=camera_from_base@Rotation.from_euler('z',grid_yaw).as_matrix()
        try:position=_estimate_fixed_pair(layout,accepted,matrix,grid_rotation,plane)
        except ValueError:return best
        shift=np.linalg.norm(position['transform'][:3,3]-best['transform'][:3,3])
        if shift>layout.preserve_position_m or position['rms_px']-best['rms_px']>layout.ambiguity:return best
        nominal=best['nominal_pair_spacing_m'];scale=best['fitted_pair_spacing_m']/nominal
        centers=np.array([layout.tags[i]['transform'][:3,3] for i in accepted])
        offsets=np.repeat(centers-centers.mean(0),4,axis=0)
        points=(objects+(scale-1)*offsets)@best['transform'][:3,:3].T+position['transform'][:3,3]
        if np.min(points[:,2])<=.005:return best
        projected=np.column_stack((matrix[0,0]*points[:,0]/points[:,2]+matrix[0,2],matrix[1,1]*points[:,1]/points[:,2]+matrix[1,2]))
        errors=np.linalg.norm(projected-images,axis=1);rms=float(np.sqrt(np.mean(errors**2)))
        if not np.isfinite(errors).all() or np.max(errors)>layout.max_error or rms>layout.max_rms:return best
        best['transform'][:3,3]=position['transform'][:3,3]
        best.update(rms_px=rms,max_error_px=float(np.max(errors)),position_preserved=True)
    return best


def _estimate_fixed_pair(layout,accepted,matrix,rotation,translation_plane=None,yaw_axis=None):
    """Seed translation/spacing linearly, then refine pixels and optional yaw.

    With R fixed, normalized projection equations are linear in tx/ty/tz and
    tag separation. Avoid eight iterative PnP searches for every camera frame.
    """
    ids=list(accepted);refine_spacing=layout.refine_spacing_for(ids)
    objects=np.vstack([layout.tags[i]['corners'] for i in ids])
    images=np.vstack([accepted[i] for i in ids])
    centers=np.array([layout.tags[i]['transform'][:3,3] for i in ids])
    offsets=np.repeat(centers-centers.mean(0),4,axis=0)
    rotated=objects@rotation.T;directions=offsets@rotation.T
    origin=np.zeros(3) if translation_plane is None else np.asarray(translation_plane['origin'],float)
    basis=np.eye(3) if translation_plane is None else np.asarray(translation_plane['basis'],float)
    dimensions=basis.shape[1]
    base=(rotated-directions if refine_spacing else rotated)+origin
    u=(images[:,0]-matrix[0,2])/matrix[0,0];v=(images[:,1]-matrix[1,2])/matrix[1,1]
    count=dimensions+int(refine_spacing)
    equations=np.zeros((len(objects)*2,count))
    equations[0::2,:dimensions]=basis[0]-u[:,None]*basis[2]
    equations[1::2,:dimensions]=basis[1]-v[:,None]*basis[2]
    if refine_spacing:
        equations[0::2,dimensions]=directions[:,0]-u*directions[:,2]
        equations[1::2,dimensions]=directions[:,1]-v*directions[:,2]
    rhs=np.empty(len(objects)*2)
    rhs[0::2]=u*base[:,2]-base[:,0];rhs[1::2]=v*base[:,2]-base[:,1]
    initial,_,rank,_=np.linalg.lstsq(equations,rhs,rcond=None)
    if rank<count or not np.isfinite(initial).all():raise ValueError('Fixed platform pose has invalid depth/geometry')
    if refine_spacing:
        # The unweighted ray-equation seed is not the bounded pixel-error fit.
        # Clamp only its initial spacing and solve translation again. Rejecting
        # the seed discarded valid image fits near the spacing bounds.
        low_scale=1-layout.spacing_fraction;high_scale=1+layout.spacing_fraction
        if not low_scale<initial[dimensions]<high_scale:
            initial[dimensions]=np.clip(initial[dimensions],low_scale+1e-8,high_scale-1e-8)
            initial[:dimensions]=np.linalg.lstsq(equations[:,:dimensions],rhs-equations[:,dimensions]*initial[dimensions],rcond=None)[0]
    if translation_plane is None and initial[2]<=.005:raise ValueError('Fixed platform pose has invalid depth')

    if yaw_axis is not None:
        initial=np.r_[initial,0.];count+=1

    def geometry(parameters):
        actual_rotation=rotation if yaw_axis is None else Rotation.from_rotvec(yaw_axis*parameters[-1]).as_matrix()@rotation
        scale=parameters[dimensions] if refine_spacing else 1.
        rotated_points=(objects+(scale-1)*offsets)@actual_rotation.T
        return actual_rotation,rotated_points

    def points(parameters):
        return geometry(parameters)[1]+origin+basis@parameters[:dimensions]

    def residual(parameters):
        p=points(parameters)
        return np.column_stack((matrix[0,0]*p[:,0]/p[:,2]+matrix[0,2]-images[:,0],
                                matrix[1,1]*p[:,1]/p[:,2]+matrix[1,2]-images[:,1])).ravel()

    def jacobian(parameters):
        p=points(parameters);x,y,z=p.T
        jac=np.zeros((len(objects)*2,count))
        jac[0::2,:dimensions]=matrix[0,0]*(basis[0]*z[:,None]-x[:,None]*basis[2])/z[:,None]**2
        jac[1::2,:dimensions]=matrix[1,1]*(basis[1]*z[:,None]-y[:,None]*basis[2])/z[:,None]**2
        actual_rotation,rotated_points=geometry(parameters)
        if refine_spacing:
            spacing_directions=offsets@actual_rotation.T
            jac[0::2,dimensions]=matrix[0,0]*(spacing_directions[:,0]*z-x*spacing_directions[:,2])/z**2
            jac[1::2,dimensions]=matrix[1,1]*(spacing_directions[:,1]*z-y*spacing_directions[:,2])/z**2
        if yaw_axis is not None:
            derivative=np.cross(yaw_axis,rotated_points)
            jac[0::2,-1]=matrix[0,0]*(derivative[:,0]*z-x*derivative[:,2])/z**2
            jac[1::2,-1]=matrix[1,1]*(derivative[:,1]*z-y*derivative[:,2])/z**2
        return jac

    if np.min(points(initial)[:,2])<=.005:raise ValueError('Fixed platform initialization has invalid corner depths')
    low=[-np.inf]*dimensions;high=[np.inf]*dimensions
    if translation_plane is None:low[2]=.005
    if refine_spacing:low+=[1-layout.spacing_fraction];high+=[1+layout.spacing_fraction]
    if yaw_axis is not None:low+=[-math.pi];high+=[math.pi]
    fitted=least_squares(residual,initial,jac=jacobian,bounds=(low,high),x_scale='jac',max_nfev=20)
    scale=float(fitted.x[dimensions]) if refine_spacing else 1.
    if not fitted.success or (refine_spacing and abs(scale-1)>=layout.spacing_fraction*(1-1e-4)):
        raise ValueError('Fixed platform pose did not converge within calibration bounds')
    if np.min(points(fitted.x)[:,2])<=.005:raise ValueError('Fixed platform pose has invalid depth')
    errors=np.linalg.norm(residual(fitted.x).reshape(-1,2),axis=1);rms=float(np.sqrt(np.mean(errors**2)))
    if not np.isfinite(errors).all() or np.max(errors)>layout.max_error or rms>layout.max_rms:
        raise ValueError('Fixed platform pose failed reprojection checks')
    transform=np.eye(4);transform[:3,:3]=geometry(fitted.x)[0];transform[:3,3]=origin+basis@fitted.x[:dimensions]
    nominal=float(np.linalg.norm(centers[0]-centers[1]))
    return dict(transform=transform,ids=ids,rms_px=rms,max_error_px=float(np.max(errors)),
                pair_spacing_refined=refine_spacing,nominal_pair_spacing_m=nominal,fitted_pair_spacing_m=nominal*scale)
