"""Saved hand-taught rack references. Geometry records never qualify contact stops."""
import copy,hashlib,json,math,os,time
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from pinchy_bringup.control_contract import JOINTS
from .geometry import forward_kinematics
from .table_plane import model_signature

ROOT=Path(__file__).resolve().parents[3]
PATH=Path(os.environ.get('PINCHY_RACK_TEACHING_CONFIG',str(ROOT/'calibration/rack_teaching.json'))).expanduser()

def signature(root):return model_signature(ET.tostring(root,encoding='unicode'))

def revision():
    try:return hashlib.sha256(PATH.read_bytes()).hexdigest()
    except FileNotFoundError:return 'absent'

def check_revision(record):
    expected=record.get('rack_teaching_revision')
    if expected is not None and expected!=revision():raise RuntimeError('Rack teaching changed; reset the handling routine and plan again')


def read(path=None):
    if path is None:path=PATH
    if not Path(path).exists():return dict(schema_version=1,holders={})
    data=json.loads(Path(path).read_text())
    if data.get('schema_version')!=1 or not isinstance(data.get('holders'),dict):raise ValueError('Invalid rack teaching file')
    return data


def save_holder(holder,record,path=None):
    if path is None:path=PATH
    if holder not in ('pen_hole_1','pen_hole_2','pen_hole_3'):raise ValueError('Unknown holder')
    path=Path(path);data=read(path);data['holders'][holder]=copy.deepcopy(record);data['holders'][holder]['hardware_qualified']=False;path.parent.mkdir(parents=True,exist_ok=True)
    if path.exists():
        backup=path.parent/'backups'/('rack-teaching-'+str(time.time_ns())+'.json');backup.parent.mkdir(exist_ok=True);backup.write_bytes(path.read_bytes())
    temporary=path.with_suffix('.tmp');temporary.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n');os.replace(temporary,path)


def sample_pose(root,sample):
    q=sample.get('joint_radians')
    if not isinstance(q,list) or len(q)!=6 or not all(type(x) in (int,float) and math.isfinite(x) for x in q):raise ValueError('Snapshot needs six finite measured joint angles')
    for n,v in zip(JOINTS,q):
        limit=root.find(f"joint[@name='{n}']/limit")
        if limit is None or not float(limit.get('lower'))<=v<=float(limit.get('upper')):raise ValueError('Snapshot outside live '+n+' limits')
    return forward_kinematics(root,dict(zip(JOINTS,q)),'pointer_tip')


def alignment_review(root,samples):
    """Consistency of modeled bare-bore positions, never independent accuracy."""
    if len(samples)<3:raise ValueError('Need at least three alignment samples')
    datum=np.array([0.,-.087,.0188,1.]);points=[];axes=[]
    for sample in samples:
        sample_pose(root,sample)  # finite values and live limits
        mount=forward_kinematics(root,dict(zip(JOINTS,sample['joint_radians'])),'pen_holder_link')
        points.append((mount@datum)[:3]);axes.append(mount[:3,:3]@np.array([0.,-1.,0.]))
    points=np.asarray(points);center=points.mean(0);_,singular,vectors=np.linalg.svd(points-center,full_matrices=False);axis=vectors[0]
    if axis[2]>0:axis=-axis
    along=(points-center)@axis;residual=np.linalg.norm(points-center-np.outer(along,axis),axis=1)
    spread=float(np.ptp(along));direction=np.degrees(np.arccos(np.clip(np.asarray(axes)@axes[0],-1,1)))
    issues=[]
    if spread<.01:issues.append('Capture more than 10 mm of travel to assess alignment')
    if residual.max()>.002:issues.append('Modeled bare-bore points deviate more than 2 mm from a straight line')
    if np.any(np.diff(along)<=0):issues.append('Samples are not consistently descending; recapture the indicated points')
    if np.linalg.norm(points[:,:2]-points[0,:2],axis=1).max()>.002:issues.append('Samples drift sideways by more than 2 mm; review before using a vertical pickup line')
    if direction.max()>3:issues.append('Bore direction changed more than 3 degrees; keep the bore aligned with the pen')
    return dict(datum_frame='pen_holder_link',datum_xyz_m=datum[:3].tolist(),points_m=points.tolist(),axis_down=axis.tolist(),span_m=spread,rms_m=float(np.sqrt(np.mean(residual**2))),max_error_m=float(residual.max()),residuals_m=residual.tolist(),worst_point=int(np.argmax(residual))+1,tilt_deg=float(np.degrees(np.arccos(np.clip(-axis[2],-1,1)))),max_direction_change_deg=float(direction.max()),warnings=issues,model_consistent=not issues,independent_physical_accuracy_verified=False)


def review(root,record):
    if record.get('model_signature')!=signature(root):raise ValueError('Rack teaching is stale: model/zeros/limits changed; recapture the three points')
    snapshots=record['snapshots'];top,middle,bottom=[sample_pose(root,snapshots[k]) for k in ('top','middle','bottom')]
    axis=top[:3,2];delta=bottom[:3,3]-top[:3,3];length=float(delta@axis);mid=float((middle[:3,3]-top[:3,3])@axis)
    lateral=max(float(np.linalg.norm(delta-axis*length)),float(np.linalg.norm(middle[:3,3]-top[:3,3]-axis*mid)))
    normal=max(float(np.linalg.norm(t[:3,2]-axis)) for t in (middle,bottom))
    issues=[]
    if not .05<=length<=.10:issues.append('Top-to-bottom insertion must be 50..100 mm for the current pickup settings')
    if not 0<mid<length:issues.append('Middle must lie between top and bottom')
    if axis[2]>-.999:issues.append('Top pen direction must point vertically down (within about 2.5 degrees)')
    if lateral>.002:issues.append('Points deviate more than 2 mm from the top pen axis')
    if normal>.035:issues.append('Pen direction changes more than about 2 degrees')
    distinct=min(np.linalg.norm(middle[:3,3]-top[:3,3]),np.linalg.norm(bottom[:3,3]-middle[:3,3]))>.0001
    return dict(length_m=length,middle_depth_m=mid,max_lateral_error_m=lateral,max_axis_difference=normal,bottom_contact_recorded=bool((snapshots['bottom'].get('pressure') or {}).get('contact')),issues=issues,warnings=issues,record_usable=bool(distinct and length>.001),straight_line_compatible=bool(0<mid<length and lateral<=.002 and normal<=.035),planning_usable=not issues)


def active_record(root,holder,path=None):
    record=read(path)['holders'].get(holder)
    if not record or not record.get('active'):return None
    report=review(root,record)
    if not report['record_usable']:raise ValueError('Taught record has coincident/reversed points; capture distinct top/middle/bottom poses')
    if report['warnings'] and record.get('warnings_accepted') is not True:raise ValueError('Acknowledge the teaching warnings with pickup_teach --review-existing before activating this record')
    if record.get('planning_mode') not in (None,'top_vertical'):raise ValueError('Unknown taught pickup planning mode')
    if record.get('planning_mode')=='top_vertical':
        offset=record.get('world_xy_offset_m',[0.,0.])
        if not isinstance(offset,list) or len(offset)!=2 or any(type(v) not in (int,float) or not math.isfinite(v) or abs(v)>.05 for v in offset):raise ValueError('Taught world XY offset needs two finite values within +/-50 mm')
        span=vertical_span(root,record);stored=record.get('vertical_span_m');above=record.get('approach_above_m',0.)
        if type(stored) not in (int,float) or not math.isfinite(stored) or abs(stored-span)>1e-8:raise ValueError('Saved vertical span does not match the captured endpoints')
        if type(above) not in (int,float) or not math.isfinite(above) or not 0<=above<=.03:raise ValueError('Taught approach clearance must be 0..30 mm')
    return record


def taught_seat(root,holder):
    record=active_record(root,holder)
    if record is None:return None
    if record.get('planning_mode')=='top_vertical':
        top=sample_pose(root,record['snapshots']['top']);seat=top.copy();seat[:2,3]+=np.asarray(record.get('world_xy_offset_m',[0.,0.]));seat[2,3]-=vertical_span(root,record);return seat
    if not review(root,record)['straight_line_compatible']:
        raise ValueError('Teaching warnings were accepted, but these poses do not fit the straight insertion planner. Check bore/TCP alignment; no endpoint is silently projected onto a different path')
    top=sample_pose(root,record['snapshots']['top']);seat=top.copy();seat[:3,3]+=top[:3,2]*review(root,record)['length_m'];return seat


def vertical_span(root,record):
    top=sample_pose(root,record['snapshots']['top']);bottom=sample_pose(root,record['snapshots']['bottom'])
    span=float(top[2,3]-bottom[2,3])
    if not .001<=span<=.10:raise ValueError('Saved vertical insertion span must be 1..100 mm')
    return span


def default_depth(holder):
    record=read()['holders'].get(holder)
    if not record or not record.get('active'):return None
    if record.get('planning_mode')=='top_vertical':return record['vertical_span_m']+record.get('approach_above_m',0.)
    return record['review']['length_m']
