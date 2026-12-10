"""Pen touch-off of a face's four corners: register the platform pose in the arm's own frame.

The pen tip is put on each physical corner of the mounted object's drawing face (fine_teach,
commanded joint angles through the same model FK the planner uses). The platform pose (top
centre x, y, z and yaw; it stays level) is then fitted so the modeled corners land on the
touched ones. This absorbs camera-to-arm error and the arm's local kinematic error at the
face, because drawing targets go through the same FK.

The fitted pose is written to the drawing setup. The camera pose seen at touch-off is kept in
``calibration/platform_touch_off.json``, so a later camera reading of the same platform can be
corrected by the same offset (expressed in the platform frame, so it follows the platform as it
moves or turns, whichever object is mounted on it). The offset can be switched off and on
(`set_enabled`) without losing it. A touch-off saved while the camera did not see the platform
gets its camera reference later with `link_camera`, if the platform has not moved since.
"""
import json,math,struct,time
from pathlib import Path
import numpy as np

from .drawing_surfaces import PATCHES,OBJECT_MESHES,object_pose,patch_point,default_setup_path

CORNER_NAMES=('bottom-left','bottom-right','top-right','top-left')   # in the patch's u (right), v (up) view


def touch_off_path():return default_setup_path().with_name('platform_touch_off.json')


def _mesh_vertices(object_name):
    from ament_index_python.packages import get_package_share_directory
    uri=OBJECT_MESHES[object_name];package,rest=uri[len('package://'):].split('/',1)
    data=(Path(get_package_share_directory(package))/rest).read_bytes()
    if data[:5]==b'solid' and b'facet' in data[:400]:
        v=np.array([[float(x) for x in line.split()[1:4]] for line in data.decode().splitlines() if line.strip().startswith('vertex')])
    else:
        count=struct.unpack('<I',data[80:84])[0]
        v=np.frombuffer(data[84:84+count*50],dtype=np.dtype([('n','<3f4'),('v','<9f4'),('a','<u2')]))['v'].reshape(-1,3).astype(float)
    return v/1000. if np.ptp(v)>5 else v   # STL in mm


def face_frame(patch_id):
    """Object-frame origin (patch centre), u, v unit axes and outward normal of a flat patch."""
    if PATCHES[patch_id]['surface']['kind']!='plane':raise ValueError(f'{patch_id} is curved; corner touch-off needs a flat face')
    origin,normal=patch_point(patch_id,0.,0.)
    u=patch_point(patch_id,1.,0.)[0]-origin;v=patch_point(patch_id,0.,1.)[0]-origin
    return origin,u/np.linalg.norm(u),v/np.linalg.norm(v),normal


def corner_uv(patch_id,vertices=None):
    """Physical face corners in patch (u, v) mm, CORNER_NAMES order: from the mesh, else extent + 2 mm."""
    origin,u,v,normal=face_frame(patch_id)
    width,height=PATCHES[patch_id]['extent_mm']
    fallback=np.array([[-width/2-2,-height/2-2],[width/2+2,-height/2-2],[width/2+2,height/2+2],[-width/2-2,height/2+2]])
    try:
        points=_mesh_vertices(PATCHES[patch_id]['object']) if vertices is None else np.asarray(vertices,float)
        on=points[np.abs((points-origin)@normal)<2e-4]
        if len(on)<4:return fallback
        uv=np.c_[(on-origin)@u,(on-origin)@v]*1000.
        box=np.array([[uv[:,0].min(),uv[:,1].min()],[uv[:,0].max(),uv[:,1].min()],[uv[:,0].max(),uv[:,1].max()],[uv[:,0].min(),uv[:,1].max()]])
        # A rectangular face: each box corner must be an actual vertex (within 0.5 mm), and the
        # drawing patch must sit inside it.
        if any(np.min(np.linalg.norm(uv-c,axis=1))>.5 for c in box):return fallback
        if box[0,0]>-width/2+1e-6 or box[0,1]>-height/2+1e-6 or box[2,0]<width/2-1e-6 or box[2,1]<height/2-1e-6:return fallback
        return box
    except Exception:
        return fallback


def modeled_corners(setup,patch_id,uv=None):
    """base_link corner points (m) for the setup's current platform pose."""
    uv=corner_uv(patch_id) if uv is None else uv
    origin,u,v,_=face_frame(patch_id);pose=object_pose(setup)
    local=origin+np.outer(uv[:,0]/1000.,u)+np.outer(uv[:,1]/1000.,v)
    return local@pose[:3,:3].T+pose[:3,3]


MAX_FIT_TILT_DEG=8.


def _plane_normal(points):
    points=np.asarray(points,float);_,s,vt=np.linalg.svd(points-points.mean(0))
    if s[1]<1e-3*max(s[0],1e-12):raise ValueError('The touched corners lie on a line; touch corners on both sides of the face')
    return vt[2],float(s[2]/math.sqrt(len(points)))


def fit_platform(setup,modeled,touched,modeled_all=None,tilt=False):
    """Rigid fit of the platform pose that moves the `modeled` corners onto the `touched` ones.

    Default: a level fit (top centre and yaw). The modelled face keeps its angle (45 degrees for
    plane_45_deg) and is centred on the touched corners: their mean lands on the modelled corners'
    mean, so the corners' offsets along the face normal average to zero.

    Owner decision, December 9: the object model is correct and the touched corners carry the
    arm's own error (the 05:33 slope corners came out 4.7 degrees steeper and 10 mm wider than the
    printed face), so the face is not tilted onto them. `tilt=True` still turns the face onto the
    plane through the touched corners, for a face that really is mounted tilted.

    Returns (top_center_m, yaw_deg, residuals_m per corner, summary); summary['tilt_deg'] is the
    platform tilt (rotation vector in degrees, platform frame) to save with the pose, or None."""
    from scipy.spatial.transform import Rotation
    modeled=np.asarray(modeled,float);touched=np.asarray(touched,float)
    if modeled.shape!=touched.shape or len(modeled)<3:raise ValueError('Need at least three touched corners')
    centre=np.asarray(setup['platform']['top_center_m'],float)
    a=modeled[:,:2]-modeled[:,:2].mean(0);b=touched[:,:2]-touched[:,:2].mean(0)
    turn=math.atan2(float(np.sum(a[:,0]*b[:,1]-a[:,1]*b[:,0])),float(np.sum(a[:,0]*b[:,0]+a[:,1]*b[:,1])))
    c,s=math.cos(turn),math.sin(turn);rz=np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
    moved=(modeled-centre)@rz.T+centre
    shift=touched.mean(0)-moved.mean(0)
    fitted=moved+shift
    new_centre=centre+shift;new_yaw=setup['platform']['yaw_deg']+math.degrees(turn)
    every=((np.asarray(modeled_all,float)-centre)@rz.T+centre+shift) if modeled_all is not None else fitted.copy()
    old_tilt=Rotation.from_rotvec(setup['platform'].get('tilt_deg') or [0.,0.,0.],degrees=True)
    summary=dict(shift_m=shift.tolist(),turn_deg=math.degrees(turn),tilt_deg=None,tilt_angle_deg=0.)
    if tilt:
        normal,_=_plane_normal(fitted);want,flatness=_plane_normal(touched)
        if want@normal<0:want=-want
        angle=math.acos(float(np.clip(want@normal,-1.,1.)))
        summary.update(touched_flatness_rms_m=flatness,tilt_angle_deg=math.degrees(angle))
        if math.degrees(angle)>MAX_FIT_TILT_DEG:raise ValueError(f'The touched corners are {math.degrees(angle):.1f}° off the modelled face (limit {MAX_FIT_TILT_DEG:g}°); a corner is probably wrong: undo and redo it')
        axis=np.cross(normal,want);norm=float(np.linalg.norm(axis))
        turn_onto=Rotation.from_rotvec(axis/norm*angle) if norm>1e-12 else Rotation.identity()
        pivot=fitted.mean(0);r=turn_onto.as_matrix()
        lift=float((touched.mean(0)-pivot)@want)*want
        place=lambda p:(np.asarray(p)-pivot)@r.T+pivot+lift
        fitted=place(fitted);every=place(every);new_centre=place(new_centre)
        yaw=Rotation.from_euler('z',new_yaw,degrees=True)
        local=(yaw.inv()*turn_onto*yaw*old_tilt).as_rotvec(degrees=True)
        summary['tilt_deg']=[float(v) for v in local] if np.linalg.norm(local)>1e-3 else None
    elif setup['platform'].get('tilt_deg'):summary['tilt_deg']=list(setup['platform']['tilt_deg'])
    residuals=np.linalg.norm(fitted-touched,axis=1)
    normal,_=_plane_normal(fitted)
    summary.update(fitted_corners_m=every.tolist(),normal_residuals_m=((touched-fitted)@normal).tolist())
    return new_centre.tolist(),new_yaw,residuals.tolist(),summary


def write_reference(camera_xyz,camera_yaw_deg,touched_xyz,touched_yaw_deg,detail,path=None):
    """Remember camera vs touched pose so later camera readings get the same correction."""
    path=touch_off_path() if path is None else Path(path)
    archive(path)
    data=dict(format='pinchy.platform_touch_off',version=1,enabled=True,time_unix=time.time(),camera=None if camera_xyz is None else dict(top_center_m=list(camera_xyz),yaw_deg=float(camera_yaw_deg)),
              touched=dict(top_center_m=list(touched_xyz),yaw_deg=float(touched_yaw_deg)),**detail)
    _set_offset(data)
    _write(path,data)
    return data


def _set_offset(data):
    """The correction itself: offset of the touched platform from the camera's, in the platform's own frame."""
    camera=data.get('camera')
    if not camera:return
    a=math.radians(camera['yaw_deg']);delta=np.subtract(data['touched']['top_center_m'],camera['top_center_m'])
    data['offset_in_platform_frame_m']=[math.cos(a)*delta[0]+math.sin(a)*delta[1],-math.sin(a)*delta[0]+math.cos(a)*delta[1],float(delta[2])]
    data['yaw_offset_deg']=float(data['touched']['yaw_deg']-camera['yaw_deg'])


def saved(path=None):
    """The saved pen calibration whether it is switched on or off, else None."""
    path=touch_off_path() if path is None else Path(path)
    try:return json.loads(path.read_text())
    except (OSError,ValueError):return None


def set_enabled(on,path=None):
    """Add (on) or leave out (off) the pen offset; the calibration stays on disk. False if there is none."""
    path=touch_off_path() if path is None else Path(path)
    data=saved(path)
    if not data:return False
    if bool(data.get('enabled',True))!=bool(on):
        archive(path);data['enabled']=bool(on);data['toggled_unix']=time.time();_write(path,data)
    return True


def link_camera(camera_xyz,camera_yaw_deg,path=None):
    """Give a calibration saved without a camera view its camera reference now, so it becomes an
    offset that follows the camera. Right only if the platform has not moved since the touch-off
    (check the corners first)."""
    path=touch_off_path() if path is None else Path(path)
    data=active(path)
    if not data:raise ValueError('No face pen calibration is on')
    if data.get('camera'):raise ValueError('The face pen calibration already has a camera reference')
    archive(path);data['camera']=dict(top_center_m=[float(v) for v in camera_xyz],yaw_deg=float(camera_yaw_deg));data['camera_linked_unix']=time.time()
    _set_offset(data);_write(path,data);return data


def move_reference(touched_xyz,touched_yaw_deg,note,path=None):
    """Replace the touched platform pose (e.g. re-centred after a corner check); the camera reference stays."""
    path=touch_off_path() if path is None else Path(path)
    data=active(path)
    if not data:raise ValueError('No face pen calibration is on')
    archive(path);data['touched']=dict(top_center_m=[float(v) for v in touched_xyz],yaw_deg=float(touched_yaw_deg))
    data.setdefault('adjustments',[]).append(dict(time_unix=time.time(),note=str(note)));_set_offset(data);_write(path,data);return data


def _write(path,data):
    tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(data,indent=2)+'\n');tmp.replace(path)


def archive(path=None):
    """Keep every earlier calibration in calibration/backups before it is replaced or reset."""
    path=touch_off_path() if path is None else Path(path)
    if path.exists():
        folder=path.parent/'backups';folder.mkdir(exist_ok=True)
        (folder/f"platform_touch_off-{time.strftime('%Y%m%dT%H%M%S')}-{time.time_ns()%10**9:09d}.json").write_text(path.read_text())


def active(path=None):
    """The saved pen calibration if it is switched on, else None."""
    path=touch_off_path() if path is None else Path(path)
    try:data=json.loads(path.read_text())
    except (OSError,ValueError):return None
    return data if data.get('enabled',True) else None


def locked(path=None):
    """True when a pen calibration is on but has no camera reference: the touched placement must not be replaced."""
    data=active(path);return bool(data) and not data.get('camera')


def reset(path=None):
    """Switch the pen calibration off (kept on disk and in backups). Returns True if one was on."""
    path=touch_off_path() if path is None else Path(path)
    data=active(path)
    if not data:return False
    archive(path);data['enabled']=False;data['reset_unix']=time.time();_write(path,data);return True


def describe(path=None):
    data=active(path)
    if not data:
        return ('Face pen offset: OFF, camera placement used as-is (a saved calibration is kept; tick “Add the pen offset” to use it).'
                if saved(path) else 'Face pen calibration: none saved (camera placement used as-is)')
    when=time.strftime('%b %d %H:%M',time.localtime(data.get('time_unix',0)))
    shift=data.get('shift_m') or [0,0,0]
    return (f"Face pen calibration: ON, saved {when} on {data.get('patch_id','?')} ({len(data.get('corners',[]))} corners). "
            +(f"Kept as an offset from the camera's platform pose ({np.linalg.norm(data['offset_in_platform_frame_m'])*1000:.1f} mm, {data['yaw_offset_deg']:+.1f}°), so it follows the platform."
              if data.get('camera') else 'No camera reference yet: the touched placement is locked (camera follow paused). If the platform has not moved since, Link the camera; else untick the offset.'))


def touched_tilt(path=None):
    """Platform tilt (rotation vector, degrees, platform frame) from an active pen calibration, or None.

    The camera only sees a level pose; poses corrected by the touch-off keep its tilt."""
    data=active(path)
    return list(data['tilt_deg']) if data and data.get('tilt_deg') else None


def corrected(xyz,yaw_deg,path=None):
    """A camera platform pose corrected by the last touch-off (offset kept in the platform frame).

    Returns (xyz, yaw_deg, applied): unchanged when there is no touch-off with a camera reference."""
    data=active(path)
    if not data:return list(xyz),float(yaw_deg),False
    camera=data.get('camera')
    if not camera:return list(xyz),float(yaw_deg),False
    a=math.radians(camera['yaw_deg']);delta=np.subtract(data['touched']['top_center_m'],camera['top_center_m'])
    local=np.array([math.cos(a)*delta[0]+math.sin(a)*delta[1],-math.sin(a)*delta[0]+math.cos(a)*delta[1],delta[2]])
    b=math.radians(yaw_deg);world=np.array([math.cos(b)*local[0]-math.sin(b)*local[1],math.sin(b)*local[0]+math.cos(b)*local[1],local[2]])
    turn=data['touched']['yaw_deg']-camera['yaw_deg']
    return (np.asarray(xyz,float)+world).tolist(),float(yaw_deg)+turn,True
