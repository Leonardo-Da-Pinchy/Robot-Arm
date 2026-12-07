"""Camera display subscribed to the tracker; never opens the camera itself."""
import json,sys,time
import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter,ParameterValue,ParameterType
from python_qt_binding.QtCore import Qt,QTimer
from python_qt_binding.QtGui import QImage,QPixmap
from python_qt_binding.QtWidgets import QApplication,QWidget,QVBoxLayout,QLabel


def image_array(message):
    if message.encoding not in ('bgr8','rgb8') or message.height<=0 or message.width<=0 or message.step<message.width*3:
        raise ValueError('Expected a valid BGR/RGB camera image')
    raw=np.frombuffer(message.data,dtype=np.uint8)
    if raw.size!=message.height*message.step:raise ValueError('Incomplete image buffer')
    pixels=raw.reshape(message.height,message.step)[:,:message.width*3].reshape(message.height,message.width,3).copy()
    return cv2.cvtColor(pixels,cv2.COLOR_RGB2BGR) if message.encoding=='rgb8' else pixels


def annotated(message,detections,status):
    image=image_array(message);stamp=message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec
    if detections.get('stamp_ns')==stamp:
        used=set(status.get('used_ids',[]))
        for row in detections.get('tags',[]):
            corners=np.asarray(row['corners'],dtype=float)
            if corners.shape!=(4,2) or not np.isfinite(corners).all():continue
            color=(0,220,0) if row['id'] in used else (0,190,255)
            corners=corners.astype(np.int32);cv2.polylines(image,[corners],True,color,2)
            x,y=np.min(corners,axis=0);x=max(0,min(int(x),image.shape[1]-100));y=max(17,min(int(y)-5,image.shape[0]-4))
            cv2.putText(image,f"ID {row['id']}",(x,y),cv2.FONT_HERSHEY_SIMPLEX,.55,color,2,cv2.LINE_AA)
    return cv2.cvtColor(image,cv2.COLOR_BGR2RGB)


class CameraView(QWidget):
    def __init__(self,node):
        super().__init__();self.node=node;self.executor=SingleThreadedExecutor(context=node.context);self.executor.add_node(node)
        self.last_image=None;self.image_at=0.;self.detections={};self.status={};self.frame_id=None;self.first_frame=True;self.future=None;self.enabled=False;self.next_enable=0.
        self.setWindowTitle('Pinchy camera — AprilTag detections');layout=QVBoxLayout(self)
        self.info=QLabel('Waiting for the platform tracker…');self.info.setWordWrap(True);layout.addWidget(self.info)
        self.picture=QLabel('Waiting for camera image');self.picture.setAlignment(Qt.AlignCenter);self.picture.setMinimumSize(640,480);layout.addWidget(self.picture)
        note=QLabel('Green: tags used in the platform fit. Amber: other detections. Closing this view leaves tracking running.');note.setWordWrap(True);layout.addWidget(note)
        self.subs=[node.create_subscription(Image,'/pinchy_perception/debug_image',self.image,qos_profile_sensor_data),
            node.create_subscription(String,'/pinchy_perception/detections',lambda m:setattr(self,'detections',json.loads(m.data)),10),
            node.create_subscription(String,'/pinchy_perception/status',lambda m:setattr(self,'status',json.loads(m.data)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))]
        self.client=node.create_client(SetParameters,'/pinchy_platform_tracker/set_parameters')
        self.timer=QTimer(self);self.timer.timeout.connect(self.refresh);self.timer.start(30);self.resize(800,620)
    def image(self,message):self.last_image=message;self.image_at=time.monotonic()
    def refresh(self):
        for _ in range(4):self.executor.spin_once(timeout_sec=0.)
        now=time.monotonic()
        if self.future is not None and self.future.done():
            try:self.enabled=all(r.successful for r in self.future.result().results)
            except Exception:self.enabled=False
            self.future=None;self.next_enable=now+2.
        if not self.enabled and self.future is None and now>=self.next_enable and self.client.service_is_ready():
            request=SetParameters.Request(parameters=[Parameter(name='publish_debug_image',value=ParameterValue(type=ParameterType.PARAMETER_BOOL,bool_value=True))])
            self.future=self.client.call_async(request)
        state=self.status;ids=state.get('visible_ids',[]);reason=state.get('reason','Waiting for tracker')
        self.info.setText(f"Camera sees IDs: {ids} | {reason}\n"+('Registration verified' if state.get('registration_ready') else 'Platform layout/camera registration not yet verified'))
        if self.last_image is None or now-self.image_at>1.:
            self.picture.setText('No fresh camera image — tracker unavailable or camera disconnected');self.frame_id=None;return
        stamp=self.last_image.header.stamp
        key=(stamp.sec,stamp.nanosec,self.detections.get('stamp_ns'))
        if key==self.frame_id:return
        try:
            rgb=annotated(self.last_image,self.detections,state);height,width=rgb.shape[:2]
            picture=QImage(rgb.data,width,height,rgb.strides[0],QImage.Format_RGB888).copy()
            self.picture.setPixmap(QPixmap.fromImage(picture).scaled(self.picture.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation));self.frame_id=key
            if self.first_frame:
                self.node.get_logger().info(f"Camera view displaying {width}x{height} images from {self.last_image.header.frame_id}");self.first_frame=False
        except ValueError as error:self.picture.setText(str(error))
    def closeEvent(self,event):
        self.timer.stop();self.executor.shutdown()
        for sub in self.subs:self.node.destroy_subscription(sub)
        self.node.destroy_client(self.client);event.accept()


def main():
    rclpy.init();app=QApplication(sys.argv);node=rclpy.create_node('pinchy_camera_view');window=CameraView(node);window.show()
    try:return app.exec()
    finally:
        window.timer.stop();window.executor.shutdown();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
