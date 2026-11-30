"""Read-only contact-point geometry, plane fitting and portable table profiles."""
import hashlib,json,math,os,tempfile,shutil
from pathlib import Path
from datetime import datetime,timezone
import xml.etree.ElementTree as ET
import numpy as np


def default_path(hardware=True):
    if os.environ.get('PINCHY_TABLE_PLANE_CONFIG'):return Path(os.environ['PINCHY_TABLE_PLANE_CONFIG']).expanduser()
    name='table_plane.json' if hardware else 'table_plane.mock.json'
    for parent in Path(__file__).resolve().parents:
        if (parent/'calibration/arm.json').exists():return parent/'calibration'/name
    return Path.home()/'.config/pinchy'/name


def model_signature(model):
    root=ET.fromstring(model);cal=[]
    control=root.find('ros2_control')
    if control is not None:
        for joint in control.findall('joint'):
            params={p.get('name'):p.text for p in joint.findall('param')}
            cal.append([joint.get('name'),int(params['zero_tick'])%4096 if 'zero_tick' in params else None,params.get('direction')])
        root.remove(control)
    root.set('name','table_geometry')
    return hashlib.sha256((ET.tostring(root,encoding='unicode')+json.dumps(cal,sort_keys=True)).encode()).hexdigest()


def fit(samples,max_error_m=.002,mode='free'):
    if mode not in ('free','base_parallel'):raise ValueError('Unknown table fit mode')
    if not isinstance(samples,list) or not 3<=len(samples)<=100:raise ValueError('Capture 3–100 points; 6–10 spread-out contacts are recommended')
    points=np.asarray([p['xyz_m'] for p in samples],float)
    if points.shape!=(len(samples),3) or not np.isfinite(points).all():raise ValueError('Finite XYZ samples required')
    center=points.mean(0);_,singular,v=np.linalg.svd(points-center,full_matrices=False)
    if singular[1]<.01 or singular[1]/singular[0]<.05:raise ValueError('Samples are clustered/collinear; spread them across the table in two directions')
    unconstrained_normal=v[-1].copy();unconstrained_normal*=1 if unconstrained_normal[2]>=0 else -1
    normal=unconstrained_normal.copy()
    if mode=='base_parallel':
        xy=np.linalg.svd(points[:,:2]-center[:2],compute_uv=False)
        if xy[1]<.01 or xy[1]/xy[0]<.05:raise ValueError('Spread contacts across both base XY directions')
        normal=np.array([0.,0.,1.])
    if normal[2]<.5:raise ValueError('Fitted surface is too steep for this table-plane tool')
    residual=(points-center)@normal
    if not math.isfinite(max_error_m) or not 0<max_error_m<=.02:raise ValueError('Fit tolerance must be positive and at most 20 mm')
    if max(abs(residual))>max_error_m:raise ValueError(f'Contacts disagree by up to {max(abs(residual))*1000:.2f} mm; repeat/inspect contacts')
    for sample in samples:
        if 'normal_into_table' in sample:
            direction=np.asarray(sample['normal_into_table'],float)
            if direction.shape!=(3,) or not np.isfinite(direction).all() or not np.isclose(np.linalg.norm(direction),1.,atol=1e-6) or direction@normal>-math.cos(math.radians(10)):
                raise ValueError('Face orientations disagree with flush table contact; verify datum and seating')
    tangent=np.array([1.,0.,0.]);tangent-=normal*(tangent@normal);tangent/=np.linalg.norm(tangent)
    rotation=np.column_stack([tangent,np.cross(normal,tangent),normal]);local=(points-center)@rotation
    low=local[:,:2].min(0)-.02;high=local[:,:2].max(0)+.02
    patch_center=center+rotation[:,:2]@((low+high)/2)
    return dict(normal=normal.tolist(),offset_m=float(-normal@center),center_m=patch_center.tolist(),rotation=rotation.tolist(),size_xy_m=(high-low).tolist(),
        rms_m=float(np.sqrt(np.mean(residual**2))),max_error_m=float(max(abs(residual))),residuals_m=residual.tolist(),spread_singular_values_m=singular.tolist(),
        unconstrained_normal=unconstrained_normal.tolist(),unconstrained_tilt_deg=float(math.degrees(math.acos(np.clip(unconstrained_normal[2],-1.,1.)))),
        unconstrained_rms_m=float(np.sqrt(np.mean(((points-center)@unconstrained_normal)**2))))


def profile(model,contact,samples,max_error_m=.002,fit_mode='free',scene_role='sampled_patch'):
    if scene_role not in ('sampled_patch','workspace_floor'):raise ValueError('Unknown table scene role')
    if scene_role=='workspace_floor' and fit_mode!='base_parallel':raise ValueError('Workspace table requires base-parallel mode')
    if contact.get('verified') is not True:raise ValueError('Confirm pen removed and contact point/flat face verified first')
    if contact.get('frame') not in ('pen_holder_link','tool0'):raise ValueError('Contact datum must be attached to the holder, not a pen TCP or stored pen hole')
    offset=np.asarray(contact.get('xyz_m'),float)
    if offset.shape!=(3,) or not np.isfinite(offset).all() or np.linalg.norm(offset)>.3:raise ValueError('Invalid contact-face offset')
    return dict(schema_version=1,frame='base_link',kind='taught_table_plane',created=datetime.now(timezone.utc).isoformat(),model_signature=model_signature(model),contact=contact,
        samples=samples,fit=fit(samples,max_error_m,fit_mode),fit_mode=fit_mode,scene_role=scene_role,fit_tolerance_m=max_error_m,extent_source='sampled patch plus 20 mm margin; table edges unmeasured',physical_tip_calibrated=False)


def validate(data,model):
    if data.get('schema_version')!=1 or data.get('kind')!='taught_table_plane' or data.get('frame')!='base_link':raise ValueError('Unsupported table-plane profile')
    if data.get('model_signature')!=model_signature(model):raise ValueError('Model/zero/direction changed; review and teach the table again')
    checked=profile(model,data['contact'],data['samples'],data['fit_tolerance_m'],data.get('fit_mode','free'),data.get('scene_role','sampled_patch'))
    for key in ('normal','offset_m','center_m','rotation','size_xy_m'):
        if not np.allclose(checked['fit'][key],data['fit'][key],atol=1e-9,rtol=0):raise ValueError('Saved plane disagrees with its contact samples')
    return data


def save(path,data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.NamedTemporaryFile('w',dir=path.parent,delete=False) as stream:
        temporary=Path(stream.name);json.dump(data,stream,indent=2,allow_nan=False);stream.write('\n');stream.flush();os.fsync(stream.fileno())
    try:
        if path.exists():shutil.copy2(path,path.with_suffix(path.suffix+'.bak'))
        os.replace(temporary,path)
    finally:temporary.unlink(missing_ok=True)
