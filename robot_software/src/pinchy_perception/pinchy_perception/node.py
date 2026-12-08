"""Headless RGB platform tracker; publishes observations, never sends motion."""
import json,math,threading,time
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped,TransformStamped,Point
from sensor_msgs.msg import Image,CameraInfo
from std_msgs.msg import String
from visualization_msgs.msg import Marker,MarkerArray
from tf2_ros import TransformBroadcaster,Buffer,TransformListener
from rclpy.time import Time
from rcl_interfaces.msg import SetParametersResult
from ament_index_python.packages import get_package_share_directory
from .platform import Layout,estimate
from .paths import default_layout


def frame_timing(ros_now_ns,now_mono,received,metadata):
    """Never turn an old globally timestamped frame into a fresh receipt stamp."""
    stamp_ns=ros_now_ns-int((now_mono-received)*1e9)
    if metadata.get('sdk_timestamp_domain')=='timestamp_domain.global_time':
        value=metadata['sdk_timestamp_ms']
        if not math.isfinite(value) or value<=0:raise ValueError('Invalid camera acquisition timestamp')
        sdk_ns=int(round(value*1e6));age=(ros_now_ns-sdk_ns)*1e-9
        if age>=0:
            stamp_ns=sdk_ns;received=now_mono-age;metadata['stamp_source']='sdk_global_time'
        else:
            metadata['stamp_source']='host_receipt';metadata['stamp_note']='SDK/global clock is ahead; visualization-only host receipt fallback'
    return stamp_ns,received


def pose_message(matrix,stamp,frame):
    out=PoseStamped();out.header.stamp=stamp;out.header.frame_id=frame
    out.pose.position.x,out.pose.position.y,out.pose.position.z=map(float,matrix[:3,3])
    q=Rotation.from_matrix(matrix[:3,:3]).as_quat()
    out.pose.orientation.x,out.pose.orientation.y,out.pose.orientation.z,out.pose.orientation.w=map(float,q)
    return out


def markers(matrix,stamp,frame,layout,qualified):
    origin=matrix[:3,3];items=[]
    for axis,color in enumerate([(1.,0.,0.),(0.,1.,0.),(0.,.4,1.)]):
        marker=Marker();marker.header.frame_id=frame;marker.header.stamp=stamp;marker.ns='observed_platform';marker.id=axis;marker.type=Marker.ARROW;marker.action=Marker.ADD;marker.pose.orientation.w=1.
        marker.points=[Point(x=float(p[0]),y=float(p[1]),z=float(p[2])) for p in (origin,origin+.05*matrix[:3,axis])]
        marker.scale.x=.003;marker.scale.y=.007;marker.scale.z=.01
        marker.color.r,marker.color.g,marker.color.b=color;marker.color.a=1.;marker.lifetime.nanosec=int(layout.max_age*1e9)%1_000_000_000;marker.lifetime.sec=int(layout.max_age)
        items.append(marker)
    if 'rectangular_8' in layout.data:
        size=layout.data['rectangular_8']['size_m'];center=matrix@np.array([0.,0.,-size[2]/2,1.])
        cube=Marker();cube.header=items[0].header;cube.ns='observed_platform';cube.id=3;cube.type=Marker.CUBE;cube.action=Marker.ADD
        cube.pose=pose_message(matrix,stamp,frame).pose;cube.pose.position.x,cube.pose.position.y,cube.pose.position.z=map(float,center[:3]);cube.scale.x,cube.scale.y,cube.scale.z=map(float,size)
        if 'visual' in layout.data:
            visual=layout.data['visual'];local=np.eye(4);local[:3,:3]=Rotation.from_euler('xyz',visual['rpy_deg'],degrees=True).as_matrix();local[:3,3]=visual['xyz_m']
            cube.type=Marker.MESH_RESOURCE;cube.mesh_resource=visual['mesh_resource'];cube.mesh_use_embedded_materials=False;cube.pose=pose_message(matrix@local,stamp,frame).pose
            scale=visual['scale'];cube.scale.x,cube.scale.y,cube.scale.z=map(float,[scale]*3 if type(scale) in (int,float) else scale)
        cube.color.r=0.1 if qualified else 1.;cube.color.g=.7;cube.color.b=.3 if qualified else .1;cube.color.a=.4;cube.lifetime=items[0].lifetime;items.append(cube)
    return MarkerArray(markers=items)


class PlatformTracker(Node):
    def __init__(self):
        super().__init__('pinchy_platform_tracker')
        # Keep image remap/color conversion from competing with the detector
        # and the shared controller/visualization processes on every CPU.
        cv2.setNumThreads(1)
        default=str(default_layout())
        for name,value in [('layout',default),('source','realsense'),('camera_serial',''),('camera_width',640),('camera_height',480),('camera_fps',30),('camera_frame','camera_color_optical_frame'),('base_frame','base_link'),('platform_frame','observed_platform'),('process_hz',10.),('detector_threads',2),('publish_debug_image',False),('camera_extrinsics_verified',False),('synthetic_visible',True)]:self.declare_parameter(name,value)
        self.layout=Layout.load(self.get_parameter('layout').value);self.source=self.get_parameter('source').value
        if self.source not in ('realsense','synthetic'):raise ValueError('source must be realsense or synthetic')
        if self.source=='realsense' and self.layout.mock_only:raise ValueError('Real camera cannot use a mock-only layout')
        self.expected_camera_pose=None
        if self.source=='realsense' and self.layout.fixed_height_m is not None:
            for parent in Path(__file__).resolve().parents:
                calibration=parent/'calibration/camera_extrinsics.json'
                if calibration.exists():
                    profile=json.loads(calibration.read_text())
                    if profile.get('enabled') and profile.get('mode')=='rigid_camera_pose':
                        self.expected_camera_pose=np.array(profile['base_from_color_optical'],float)
                    break
        width=self.get_parameter('camera_width').value;height=self.get_parameter('camera_height').value
        if type(width)!=int or type(height)!=int or not 320<=width<=3840 or not 240<=height<=2160:raise ValueError('Invalid RGB stream dimensions')
        fps=self.get_parameter('camera_fps').value
        if type(fps)!=int or not 5<=fps<=60:raise ValueError('Invalid RGB stream frame rate')
        self.add_on_set_parameters_callback(self.validate_updates)
        self.rate=float(self.get_parameter('process_hz').value)
        if not math.isfinite(self.rate) or not 1<=self.rate<=30:raise ValueError('process_hz must be 1..30')
        threads=self.get_parameter('detector_threads').value
        if type(threads)!=int or not 1<=threads<=4:raise ValueError('detector_threads must be 1..4')
        self.frame=self.get_parameter('camera_frame').value;self.base=self.get_parameter('base_frame').value;self.child=self.get_parameter('platform_frame').value
        if self.layout.fixed_base_rotation is not None and self.base!='base_link':raise ValueError('Fixed platform orientation requires base_link')
        if self.frame!= 'camera_color_optical_frame' or not self.child or self.child in (self.frame,self.base):raise ValueError('Use RGB optical frame and a distinct observed platform child')
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub=self.create_publisher(String,'/pinchy_perception/status',qos)
        self.pose_pub=self.create_publisher(PoseStamped,'/pinchy_perception/platform_pose',1)
        self.base_pub=self.create_publisher(PoseStamped,'/pinchy_perception/platform_pose_base',1)
        self.detections_pub=self.create_publisher(String,'/pinchy_perception/detections',1)
        self.markers_pub=self.create_publisher(MarkerArray,'/pinchy_perception/platform_markers',1)
        self.image_pub=self.create_publisher(Image,'/pinchy_perception/debug_image',qos_profile_sensor_data)
        self.info_pub=self.create_publisher(CameraInfo,'/pinchy_perception/camera_info',1)
        self.broadcaster=TransformBroadcaster(self);self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.lock=threading.Lock();self.latest=None;self.serial=0;self.published=-1;self.last_status=None
        self.closed=threading.Event();self.thread=threading.Thread(target=self.worker,daemon=True);self.thread.start()
        self.timer=self.create_timer(.05,self.publish)
        self.get_logger().info('Platform tracker only: no arm/grabber/scene commands. Layout verified='+str(self.layout.verified))

    def validate_updates(self,parameters):
        allowed={'synthetic_visible','publish_debug_image','camera_extrinsics_verified'}
        for parameter in parameters:
            if parameter.name not in allowed:return SetParametersResult(successful=False,reason='Restart tracking to change layout/source/camera settings')
            if type(parameter.value)!=bool:return SetParametersResult(successful=False,reason='Boolean parameter required')
        return SetParametersResult(successful=True)

    def put(self,packet):
        with self.lock:self.serial+=1;self.latest=dict(packet,sequence=self.serial)

    def synthetic(self):
        matrix=np.array([[600.,0.,320.],[0.,600.,240.],[0.,0.,1.]])
        camera=np.eye(4);first=next(iter(self.layout.tags.values()));constrained=self.constraint_rotation(Time())
        camera[:3,:3]=constrained[0] if constrained is not None else Rotation.from_euler('y',12.,degrees=True).as_matrix()@first['transform'][:3,:3].T;camera[:3,3]=[.005*math.sin(time.monotonic()),0.,.45]
        plane=self.constraint_plane(Time())
        if plane is not None:camera[:3,3]=plane['origin']+plane['basis']@np.array([.35+.005*math.sin(time.monotonic()),-.04])
        observations=[]
        if self.get_parameter('synthetic_visible').value:
            for tag_id in list(self.layout.tags)[:2]:
                points=self.layout.tags[tag_id]['corners'];pixels=cv2.projectPoints(points,cv2.Rodrigues(camera[:3,:3])[0],camera[:3,3],matrix,np.zeros(5))[0].reshape(4,2)
                observations.append(dict(id=tag_id,corners=pixels.tolist(),decision_margin=100.,hamming=0))
        return matrix,observations

    def constraint_rotation(self,stamp):
        if self.layout.fixed_base_rotation is None:return None
        base_from_camera=self.calibrated_camera_transform(stamp)[:3,:3]
        return np.array([base_from_camera.T@r for r in self.layout.fixed_base_rotations])

    def calibrated_camera_transform(self,stamp):
        try:
            relation=self.tf.lookup_transform(self.base,self.frame,stamp).transform;q=relation.rotation;p=relation.translation
            matrix=np.eye(4);matrix[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();matrix[:3,3]=[p.x,p.y,p.z]
        except Exception as error:raise ValueError('Platform constraints require available camera/base TF') from error
        if self.expected_camera_pose is not None and not np.allclose(matrix,self.expected_camera_pose,atol=1e-7,rtol=0):
            raise ValueError('Live camera TF differs from saved workspace calibration; use controlled startup to load the shared model')
        return matrix

    def constraint_plane(self,stamp):
        if self.layout.fixed_height_m is None:return None
        matrix=self.calibrated_camera_transform(stamp);rotation=matrix[:3,:3];position=matrix[:3,3]
        return dict(origin=rotation.T@(np.array([0.,0.,self.layout.fixed_height_m])-position),basis=rotation.T[:,:2])

    def worker(self):
        preferred_ids=None
        while not self.closed.is_set():
            camera=None
            try:
                if self.source=='realsense':
                    from .camera import RealSenseRGB
                    from pyapriltags import Detector
                    camera=RealSenseRGB(self.get_parameter('camera_serial').value,width=self.get_parameter('camera_width').value,height=self.get_parameter('camera_height').value,fps=self.get_parameter('camera_fps').value)
                    decimate=2. if camera.intrinsics['width']>=1280 else 1.
                    detector=Detector(families='tag36h11',nthreads=self.get_parameter('detector_threads').value,quad_decimate=decimate,refine_edges=1)
                while not self.closed.is_set():
                    began=time.monotonic();image=None;metadata={}
                    if camera is None:
                        matrix,observations=self.synthetic();received=began
                    else:
                        result=camera.read()
                        if result is None:continue
                        image,received,metadata=result;matrix=camera.matrix
                        tags=detector.detect(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY),estimate_tag_pose=False)
                        observations=[]
                        for tag in tags:
                            corners=np.asarray(tag.corners);margin=float(tag.decision_margin)
                            if corners.shape==(4,2) and np.isfinite(corners).all() and math.isfinite(margin):
                                observations.append(dict(id=int(tag.tag_id),corners=corners.tolist(),decision_margin=margin,hamming=int(tag.hamming)))
                        metadata.update(camera_serial=camera.serial,intrinsics=camera.intrinsics,detector_quad_decimate=decimate,detector_refine_edges=decimate>1.)
                    now_ns=self.get_clock().now().nanoseconds
                    stamp_ns,received=frame_timing(now_ns,time.monotonic(),received,metadata)
                    if camera is None:metadata['stamp_source']='synthetic'
                    packet=dict(received=received,stamp_ns=stamp_ns,observations=observations,matrix=matrix,metadata=metadata)
                    try:
                        constrained=self.constraint_rotation(Time(nanoseconds=stamp_ns))
                        plane=self.constraint_plane(Time(nanoseconds=stamp_ns))
                        packet['estimate']=estimate(self.layout,observations,matrix,preferred_ids=preferred_ids,fixed_rotation=constrained,translation_plane=plane)
                        preferred_ids=packet['estimate']['ids']
                    except (ValueError,cv2.error) as error:packet['error']=str(error)
                    if image is not None and self.get_parameter('publish_debug_image').value:
                        used=packet.get('estimate',{}).get('ids',[])
                        for obs in observations:cv2.polylines(image,[np.array(obs['corners'],dtype=np.int32)],True,(0,255,0) if obs['id'] in used else (0,180,255),1)
                        packet['image']=image
                    packet['processing_s']=time.monotonic()-received
                    self.put(packet);self.closed.wait(max(0.,1/self.rate-(time.monotonic()-began)))
            except Exception as error:
                self.put(dict(received=time.monotonic(),stamp_ns=self.get_clock().now().nanoseconds,error='Camera/detector error: '+str(error),observations=[],metadata={}))
                self.closed.wait(2.)
            finally:
                if camera is not None:camera.close()

    def publish(self):
        with self.lock:packet=self.latest
        age=time.monotonic()-packet['received'] if packet is not None else None
        valid=packet is not None and age<=self.layout.max_age and 'estimate' in packet
        base_available=False;new=packet is not None and packet['sequence']!=self.published
        if new:self.published=packet['sequence']
        pose=None
        if valid:
            transform=packet['estimate']['transform'];stamp=Time(nanoseconds=packet['stamp_ns']).to_msg();pose=pose_message(transform,stamp,self.frame)
            try:
                relation=self.tf.lookup_transform(self.base,self.frame,Time(nanoseconds=packet['stamp_ns'])).transform
                matrix=np.eye(4);q=relation.rotation;matrix[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();p=relation.translation;matrix[:3,3]=[p.x,p.y,p.z]
                base_pose=pose_message(matrix@transform,stamp,self.base);base_available=True
                if new:self.base_pub.publish(base_pose)
            except Exception:pass
            if new:
                self.pose_pub.publish(pose)
                tf=TransformStamped();tf.header=pose.header;tf.child_frame_id=self.child;tf.transform.translation.x=pose.pose.position.x;tf.transform.translation.y=pose.pose.position.y;tf.transform.translation.z=pose.pose.position.z;tf.transform.rotation=pose.pose.orientation
                self.broadcaster.sendTransform(tf)
                self.markers_pub.publish(markers(transform,stamp,self.frame,self.layout,bool(self.layout.verified and base_available and self.get_parameter('camera_extrinsics_verified').value and self.source!='synthetic')))
        elif new or self.last_status is None or self.last_status.get('tracking_valid'):
            self.markers_pub.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
        result=packet.get('estimate',{}) if packet else {}
        status=dict(tracking_valid=bool(valid),registration_ready=bool(valid and base_available and self.layout.verified and self.get_parameter('camera_extrinsics_verified').value and self.source!='synthetic' and packet.get('metadata',{}).get('stamp_source')=='sdk_global_time'),
            reason=('Tracking' if valid else ('No fresh camera frame' if packet is None or age>self.layout.max_age else packet.get('error','No valid platform pose'))),
            platform_id=self.layout.platform_id,frame=self.frame,child_frame=self.child,layout_signature=self.layout.signature,layout_verified=self.layout.verified,
            camera_extrinsics_verified=self.get_parameter('camera_extrinsics_verified').value,base_transform_available=base_available,source=self.source,mock_only=self.source=='synthetic',
            age_s=age,stamp_ns=packet['stamp_ns'] if packet else None,sequence=packet['sequence'] if packet else None,
            processing_s=packet.get('processing_s') if packet else None,
            visible_ids=[o['id'] for o in packet.get('observations',[])] if packet else [],used_ids=result.get('ids',[]),rejected_ids=result.get('rejected_ids',[]),
            unused_ids=result.get('unused_ids',[]),selected_face=result.get('face'),
            orientation_constrained=self.layout.fixed_base_rotation is not None,yaw_measured=self.layout.free_yaw,orientation_frame='base_link' if self.layout.fixed_base_rotation is not None else self.frame,
            position_preserved=result.get('position_preserved',False),position_constrained=self.layout.fixed_height_m is not None,tracking_plane_z_m=self.layout.fixed_height_m,
            pair_spacing_refined=result.get('pair_spacing_refined',False),nominal_pair_spacing_m=result.get('nominal_pair_spacing_m'),fitted_pair_spacing_m=result.get('fitted_pair_spacing_m'),
            reprojection_rms_px=result.get('rms_px'),maximum_corner_error_px=result.get('max_error_px'),metadata=packet.get('metadata',{}) if packet else {})
        self.status_pub.publish(String(data=json.dumps(status,allow_nan=False)));self.last_status=status
        if new:
            self.detections_pub.publish(String(data=json.dumps(dict(stamp_ns=packet['stamp_ns'],frame=self.frame,tags=packet.get('observations',[])),allow_nan=False)))
            if 'matrix' in packet:
                k=packet['matrix'];info=CameraInfo();info.header.stamp=Time(nanoseconds=packet['stamp_ns']).to_msg();info.header.frame_id=self.frame;intr=packet.get('metadata',{}).get('intrinsics',{});info.width=int(intr.get('width',640));info.height=int(intr.get('height',480));info.distortion_model='plumb_bob';info.d=[0.]*5;info.k=k.ravel().tolist();info.r=np.eye(3).ravel().tolist();info.p=np.column_stack([k,np.zeros(3)]).ravel().tolist();self.info_pub.publish(info)
            if 'image' in packet:
                image=packet['image'];msg=Image();msg.header=info.header;msg.height,msg.width=image.shape[:2];msg.encoding='bgr8';msg.step=msg.width*3;msg.data=image.tobytes();self.image_pub.publish(msg)

    def destroy_node(self):
        self.closed.set();self.thread.join(timeout=3.)
        return super().destroy_node()


def main():
    rclpy.init();node=None
    try:
        node=PlatformTracker();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
