"""Terminal setup for drawing on an object on the platform.

    platform_setup

Reads the camera-tracked platform pose once, lets the operator pick the mounted
object, saves both to calibration/drawing_setup.json and asks the motion server
to show the platform and object in the shared planning scene. The pose is a
snapshot: after it is saved nothing follows the camera, so the platform is
assumed to stay where it was captured for the whole run.

It then maps patch points (u, v in mm, see drawing_surfaces) onto the object
and writes an ordinary point-set file with a pen-up trace 5 mm off the surface.
No motion is sent from here; plan and execute the file like any other point set.
"""
import json,math,shutil,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .drawing_surfaces import PATCHES,default_setup_path,normalize_setup,surface_point

OUTPUT=Path.home()/'pinchy_inbox/object_strokes'
SHAPES=('line','circle','zigzag','square')


def marker_path():return default_setup_path().with_name('drawing_scene_active.json')


def average_pose(samples):
    """Median position and mean yaw of base_link <- platform matrices; spread for the operator."""
    if len(samples)<5:raise ValueError('Need at least five tracked platform poses')
    m=np.asarray(samples,float);xyz=np.median(m[:,:3,3],axis=0)
    yaws=np.arctan2(m[:,1,0],m[:,0,0]);yaw=math.atan2(np.sin(yaws).mean(),np.cos(yaws).mean())
    tilt=float(np.degrees(np.arccos(np.clip(m[:,2,2],-1,1))).max())
    if tilt>3.:raise ValueError(f'Tracked platform is tilted {tilt:.1f} degrees; the drawing setup needs a level platform')
    spread=float(np.linalg.norm(m[:,:3,3]-xyz,axis=1).max());yaw_spread=float(np.degrees(np.abs(np.angle(np.exp(1j*(yaws-yaw)))).max()))
    return [float(v) for v in xyz],math.degrees(yaw),spread,yaw_spread


def updated_setup(existing,obj,seating,xyz=None,yaw_deg=None,source=None,tilt_deg=None):
    """A new pose replaces the old one whole: its tilt is the given one (a pen touch-off), else level."""
    patches=[p for p,v in PATCHES.items() if v['object']==obj]
    if not patches:raise ValueError('Unknown object: '+str(obj))
    data={k:v for k,v in existing.items() if k in ('schema_version','robot_id','platform','drawing','notes')}
    data['platform']=dict(existing['platform'])
    if xyz is not None:
        data['platform'].update(top_center_m=[float(v) for v in xyz],yaw_deg=float(yaw_deg),verified=False,source=source)
        data['platform'].pop('tilt_deg',None)
        if tilt_deg is not None and math.hypot(*tilt_deg)>0:data['platform']['tilt_deg']=[float(v) for v in tilt_deg]
    data.update(mounted=dict(object=obj,seating_yaw_deg=int(seating)),enabled_patches=patches)
    return normalize_setup(data)


def shape_points(patch_id,shape,fraction=.6,count=41):
    """Example (u, v) mm points centred on the patch, inside `fraction` of its extent."""
    width,height=(fraction*v for v in PATCHES[patch_id]['extent_mm'])
    if shape=='line':return [[float(u),0.] for u in np.linspace(-width/2,width/2,9)]
    if shape=='circle':
        r=min(width,height)/2;return [[float(r*math.cos(a)),float(r*math.sin(a))] for a in np.linspace(0,2*math.pi,count)]
    if shape=='zigzag':return [[float(u),float(height/2*(1 if i%2 else -1))] for i,u in enumerate(np.linspace(-width/2,width/2,7))]
    if shape=='square':
        a,b=width/2,height/2;return [[-a,-b],[a,-b],[a,b],[-a,b],[-a,-b]]
    raise ValueError('Unknown shape: '+str(shape))


def load_points(path):
    """[[u, v], ...] mm from JSON (a list, or {"points_mm": [...]}) or from lines of `u, v`."""
    text=Path(path).expanduser().read_text()
    try:
        data=json.loads(text);data=data.get('points_mm') if isinstance(data,dict) else data
    except json.JSONDecodeError:
        data=[[float(x) for x in line.replace(',',' ').split()] for line in text.splitlines() if line.strip() and not line.lstrip().startswith('#')]
    if not isinstance(data,list) or len(data)<2 or any(not isinstance(p,(list,tuple)) or len(p)!=2 for p in data):raise ValueError('Need at least two [u, v] points in mm')
    points=[[float(u),float(v)] for u,v in data]
    if not np.isfinite(points).all():raise ValueError('Points must be finite')
    return points


def stroke_point_set(setup,patch_id,uv,name):
    """Pen-up point set following (u, v) mm on the mounted object's patch at the setup stand-off."""
    from .drawing_jobs import _point_set,_stroke_geometry
    if patch_id not in setup['enabled_patches']:raise ValueError(f'Patch {patch_id} is not on the mounted object')
    air=dict(setup,drawing=dict(setup['drawing'],mode='air',stand_off_m=max(.005,setup['drawing']['stand_off_m'])))
    waypoints,points,_=_stroke_geometry(air,patch_id,uv)
    for w in waypoints:w['contact']=False
    drawing=air['drawing']
    data=_point_set(name,waypoints,drawing,approach=True,speed=drawing['stroke_speed_m_s'],acceleration=drawing['stroke_acceleration_m_s2'],enforce=len(waypoints)>=3)
    centre,normal=surface_point(setup,patch_id,0.,0.)
    data.update(notes=f"Pen-up trace {drawing['stand_off_m']*1000:.0f} mm off {patch_id}; not contact drawing. Platform pose: {setup['platform']['source']}. "
                      'The platform is assumed not to move after capture.',
        source=dict(generator='platform_setup.stroke_point_set',patch_id=patch_id,points_mm=[[float(u),float(v)] for u,v in uv],
            platform=setup['platform'],mounted=setup['mounted'],patch_centre_m=[float(v) for v in centre],patch_normal=[float(v) for v in normal]))
    return data


def save_setup(setup):
    path=default_setup_path()
    if path.exists():
        backup=path.parent/'backups'/f'drawing-setup-{time.time_ns()}.json';backup.parent.mkdir(exist_ok=True);shutil.copy(path,backup)
    path.write_text(json.dumps({k:v for k,v in setup.items()},indent=2)+'\n');return path


def choose(prompt,options,default=None):
    for i,o in enumerate(options,1):print(f'  {i}) {o}'+('   (current)' if o==default else ''))
    while True:
        answer=input(prompt+(' [Enter keeps current]: ' if default in options else ': ')).strip()
        if not answer and default in options:return default
        if answer.isdigit() and 1<=int(answer)<=len(options):return options[int(answer)-1]
        if answer in map(str,options):return next(o for o in options if str(o)==answer)
        print('  Pick a number from the list.')


def capture(node,seconds=2.):
    """Collect fresh base_link <- platform poses from the tracker; returns (matrices, status)."""
    import rclpy
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String
    poses=[];status={}
    def pose(m):
        t=np.eye(4);q=m.pose.orientation;t[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();t[:3,3]=[m.pose.position.x,m.pose.position.y,m.pose.position.z]
        if m.header.frame_id=='base_link':poses.append(t)
    subs=[node.create_subscription(PoseStamped,'/pinchy_perception/platform_pose_base',pose,10),
          node.create_subscription(String,'/pinchy_perception/status',lambda m:status.update(json.loads(m.data)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))]
    end=time.monotonic()+seconds+3.
    while time.monotonic()<end and not (len(poses)>=20 and time.monotonic()>end-3.):rclpy.spin_once(node,timeout_sec=.05)
    for s in subs:node.destroy_subscription(s)
    return poses,status


def call(node,name,timeout=20.):
    import rclpy
    from std_srvs.srv import Trigger
    client=node.create_client(Trigger,name)
    if not client.wait_for_service(3.):return False,'Motion server is not running (or was started before this tool existed; restart the stack)'
    future=client.call_async(Trigger.Request());rclpy.spin_until_future_complete(node,future,timeout_sec=timeout)
    return (future.result().success,future.result().message) if future.done() else (False,'No answer from the motion server')


def main():
    import rclpy
    from rclpy.node import Node
    rclpy.init();node=Node('platform_setup')
    try:
        setup=normalize_setup(json.loads(default_setup_path().read_text()))
        print('\nPLATFORM SETUP   (nothing here moves the robot)\n')
        print(f"Saved platform: x {setup['platform']['top_center_m'][0]*1000:.1f}  y {setup['platform']['top_center_m'][1]*1000:.1f}  z {setup['platform']['top_center_m'][2]*1000:.1f} mm, yaw {setup['platform']['yaw_deg']:.1f} deg")
        print('Looking at the platform with the camera...')
        poses,status=capture(node);xyz=yaw=source=None
        if len(poses)>=5 and status.get('tracking_valid'):
            xyz,yaw,spread,yaw_spread=average_pose(poses)
            print(f'Camera sees it: x {xyz[0]*1000:.1f}  y {xyz[1]*1000:.1f}  z {xyz[2]*1000:.1f} mm, yaw {yaw:.1f} deg   ({len(poses)} frames, jitter {spread*1000:.1f} mm / {yaw_spread:.1f} deg)')
            if not status.get('registration_ready'):print('  Note: camera placement or tag layout is not marked verified, so this pose is unverified.')
            if input('Use the camera pose? [Y/n]: ').strip().lower() in ('n','no'):xyz=None
            else:source=f"Camera snapshot {time.strftime('%Y-%m-%d %H:%M:%S')} ({len(poses)} frames, tags {status.get('used_ids')}); platform assumed fixed afterwards"
        else:print('  No tracked platform pose ('+str(status.get('reason','tracker not running'))+'); keeping the saved pose.')
        objects=sorted({p['object'] for p in PATCHES.values()})
        print('\nWhich object is on the platform?');obj=choose('Object',objects,setup['mounted']['object'])
        print('Which way is it seated (degrees, turned about vertical)?');seating=choose('Seating',[0,90,180,270],setup['mounted']['seating_yaw_deg'])
        setup=updated_setup(setup,obj,seating,xyz,yaw,source);path=save_setup(setup);marker_path().write_text(json.dumps(dict(active=True,time=time.time()))+'\n')
        ok,message=call(node,'/pinchy_motion/apply_drawing_setup')
        print(f"\n*** SAVED {obj} (seating {seating} deg) to {path} ***");print(('Shown in the scene: ' if ok else 'NOT shown in the scene: ')+message)
        while True:
            print('\nMake an example stroke on the object?');patches=setup['enabled_patches']
            choice=choose('Face',patches+['remove platform from scene','quit'])
            if choice=='quit':break
            if choice=='remove platform from scene':
                marker_path().unlink(missing_ok=True);print(call(node,'/pinchy_motion/clear_drawing_setup')[1]);continue
            width,height=PATCHES[choice]['extent_mm'];print(f"  {PATCHES[choice]['face_name']}: {width:.0f} x {height:.0f} mm, {PATCHES[choice]['uv_description']}")
            shape=choose('Shape',list(SHAPES)+['points from a file'])
            try:
                if shape=='points from a file':
                    file=input('  File with u, v points in mm: ').strip();uv=load_points(file);label=Path(file).stem
                else:uv=shape_points(choice,shape);label=shape
                data=stroke_point_set(setup,choice,uv,f'{PATCHES[choice]["object_name"]} {PATCHES[choice]["face_name"]}: {label}')
                OUTPUT.mkdir(parents=True,exist_ok=True);out=OUTPUT/f"{choice.replace('.','_')}_{label}.json";out.write_text(json.dumps(data,indent=2)+'\n')
                print(f'*** WROTE {len(uv)} points to {out} ***\n  Plan it:  ros2 run pinchy_motion pose path {out}\n  or load the file in the point-set panel.')
            except Exception as error:print('  Could not make the stroke: '+str(error))
    except (KeyboardInterrupt,EOFError):print()
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
