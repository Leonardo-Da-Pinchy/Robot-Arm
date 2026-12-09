"""Platform/object picker shown as a right-hand column of the pose panel.

Same behaviour as the platform_setup terminal tool: snapshot the camera-tracked
platform pose, choose the mounted object, show both in the shared scene, and map
example points onto a face. Nothing here sends motion.
"""
import json,time
from collections import deque
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from python_qt_binding.QtWidgets import QGroupBox,QVBoxLayout,QHBoxLayout,QLabel,QPushButton,QComboBox,QFileDialog
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from . import platform_setup as ps
from .drawing_surfaces import PATCHES,default_setup_path,normalize_setup


class PlatformBox(QGroupBox):
    def __init__(self,node,load_point_set,compact=False):
        """compact: only Capture current placement, Object, Seating and Save and show (draw window)."""
        super().__init__('Platform object');self.node=node;self.load_point_set=load_point_set;self.poses=deque(maxlen=40);self.status={};self.captured=None
        self.setMinimumWidth(300);layout=QVBoxLayout(self)
        def label(text=''):
            w=QLabel(text);w.setWordWrap(True);layout.addWidget(w);return w
        def row(*widgets):
            line=QHBoxLayout()
            for w in widgets:line.addWidget(w)
            layout.addLayout(line)
        def button(text,slot):
            b=QPushButton(text);b.clicked.connect(slot);return b
        if compact:label('1. Capture current placement (camera)  2. Pick the object and seating  3. Save and show')
        else:label('Pick what is on the platform. The position is captured once and then stays fixed: it does not follow the camera.')
        self.saved=label();self.camera=label('Camera: waiting')
        self.capture_button=button('Capture current placement' if compact else 'Use camera position',self.capture);layout.addWidget(self.capture_button)
        self.object=QComboBox();self.seating=QComboBox()
        for name in sorted({p['object'] for p in PATCHES.values()}):self.object.addItem(next(p['object_name'] for p in PATCHES.values() if p['object']==name),name)
        for angle in (0,90,180,270):self.seating.addItem(f'turned {angle}°',angle)
        row(QLabel('Object'),self.object);row(QLabel('Seating'),self.seating)
        self.face=QComboBox();self.shape=QComboBox()
        for shape in ps.SHAPES:self.shape.addItem(shape)
        if compact:row(button('Save and show',self.save))
        else:
            row(button('Save and show',self.save),button('Remove',self.remove))
            row(QLabel('Face'),self.face);row(QLabel('Shape'),self.shape)
            row(button('Make example stroke',self.make_shape),button('Points file…',self.make_file))
        self.notice=label()
        self.object.currentIndexChanged.connect(self.fill_faces)
        node.create_subscription(PoseStamped,'/pinchy_perception/platform_pose_base',self.on_pose,10)
        node.create_subscription(String,'/pinchy_perception/status',lambda m:self.status.update(json.loads(m.data),at=time.monotonic()),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.apply=node.create_client(Trigger,'/pinchy_motion/apply_drawing_setup');self.clear=node.create_client(Trigger,'/pinchy_motion/clear_drawing_setup')
        self.setup_mtime=None
        try:
            self.setup_mtime=default_setup_path().stat().st_mtime;self.setup=normalize_setup(json.loads(default_setup_path().read_text()))
            self.object.setCurrentIndex(self.object.findData(self.setup['mounted']['object']));self.seating.setCurrentIndex(self.seating.findData(self.setup['mounted']['seating_yaw_deg']))
        except Exception as error:self.setup=None;self.notice.setText('No usable drawing setup: '+str(error))
        self.fill_faces();self.refresh()
    def on_pose(self,m):
        if m.header.frame_id!='base_link':return
        t=np.eye(4);q=m.pose.orientation;t[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();t[:3,3]=[m.pose.position.x,m.pose.position.y,m.pose.position.z];self.poses.append((time.monotonic(),t))
    def fresh(self):return [t for at,t in self.poses if time.monotonic()-at<2.]
    def fill_faces(self,*unused):
        self.face.clear()
        for patch_id,patch in PATCHES.items():
            if patch['object']==self.object.currentData():self.face.addItem(f"{patch['face_name']} ({patch['extent_mm'][0]:.0f}×{patch['extent_mm'][1]:.0f} mm)",patch_id)
    def refresh(self):
        """Called from the panel's timer."""
        self.reload()
        if self.setup:
            x,y,z=self.setup['platform']['top_center_m'];pending=' (camera position not saved yet)' if self.captured else ''
            how=' (pen touch-off)' if str(self.setup['platform'].get('source','')).startswith('Pen touch-off') else ''
            self.saved.setText(f"Saved{how}: x {x*1000:.0f}  y {y*1000:.0f}  z {z*1000:.0f} mm, yaw {self.setup['platform']['yaw_deg']:.0f}°, {self.setup['mounted']['object']}"+pending)
        poses=self.fresh()
        if len(poses)>=5:
            try:
                xyz,yaw,spread,_=ps.average_pose(poses);self.camera.setText(f'Camera: x {xyz[0]*1000:.0f}  y {xyz[1]*1000:.0f}  z {xyz[2]*1000:.0f} mm, yaw {yaw:.0f}° (jitter {spread*1000:.1f} mm)')
            except ValueError as error:self.camera.setText('Camera: '+str(error))
        else:self.camera.setText('Camera: no platform seen'+(' — '+str(self.status.get('reason')) if self.status.get('reason') not in (None,'Tracking') else ''))
        self.capture_button.setEnabled(len(poses)>=5)
    def reload(self):
        """Pick up a setup saved elsewhere (fine_teach face touch-off, another window)."""
        try:mtime=default_setup_path().stat().st_mtime
        except OSError:return
        if mtime==self.setup_mtime or self.captured:return
        try:
            self.setup=normalize_setup(json.loads(default_setup_path().read_text()));self.setup_mtime=mtime
            self.object.setCurrentIndex(self.object.findData(self.setup['mounted']['object']));self.seating.setCurrentIndex(self.seating.findData(self.setup['mounted']['seating_yaw_deg']))
        except Exception as error:self.notice.setText('Drawing setup changed but could not be read: '+str(error))
    def capture(self):
        try:
            from .face_touch_off import corrected,locked
            if locked():raise ValueError('A face pen calibration without a camera reference is on, so the touched placement is kept. Reset it in the draw window to use the camera again.')
            xyz,yaw,spread,yaw_spread=ps.average_pose(self.fresh());xyz,yaw,touched=corrected(xyz,yaw)
            self.captured=(xyz,yaw,f"Camera snapshot {time.strftime('%Y-%m-%d %H:%M:%S')} ({len(self.fresh())} frames, tags {self.status.get('used_ids')}"+(', corrected by the pen touch-off' if touched else '')+"); platform assumed fixed afterwards")
            self.notice.setText(f'Placement captured: x {xyz[0]*1000:.0f}  y {xyz[1]*1000:.0f} mm, yaw {yaw:.0f}°. Press Save and show to use it.')
        except ValueError as error:self.notice.setText(str(error))
    def select_object(self,name):
        index=self.object.findData(name)
        if index<0:raise ValueError('Unknown object: '+str(name))
        self.object.setCurrentIndex(index)
    def save(self,checked=False,on_done=None):
        try:
            if self.setup is None:raise ValueError('calibration/drawing_setup.json is missing or invalid')
            xyz,yaw,source=self.captured or (None,None,None)
            from .face_touch_off import touched_tilt
            tilt=touched_tilt() if xyz is not None else None   # a camera pose corrected by the pen touch-off keeps its tilt
            self.setup=ps.updated_setup(self.setup,self.object.currentData(),self.seating.currentData(),xyz,yaw,source,tilt);ps.save_setup(self.setup);self.captured=None;self.setup_mtime=default_setup_path().stat().st_mtime
            ps.marker_path().write_text(json.dumps(dict(active=True,time=time.time()))+'\n')
            self.request(self.apply,'SAVED '+time.strftime('%H:%M:%S')+'. ',on_done)
        except Exception as error:
            self.notice.setText('Not saved: '+str(error))
            if on_done:on_done(False,str(error))
    def remove(self,checked=False,on_done=None):
        ps.marker_path().unlink(missing_ok=True);self.request(self.clear,'',on_done)
    def request(self,client,prefix,on_done=None):
        if not client.service_is_ready():
            self.notice.setText(prefix+'Motion server not ready, so the scene was not updated.')
            if on_done:on_done(False,'Motion server not ready')
            return
        self.notice.setText(prefix+'Updating scene…')
        def done(future):
            try:result=future.result();ok,text=result.success,result.message
            except Exception as error:ok,text=False,str(error)
            self.notice.setText(prefix+('' if ok else 'Scene NOT updated: ')+text)
            if on_done:on_done(ok,text)
        client.call_async(Trigger.Request()).add_done_callback(done)
    def make(self,uv,label):
        try:
            if self.setup is None or self.setup['mounted']['object']!=self.object.currentData():raise ValueError('Press Save and show for this object first')
            patch=self.face.currentData();data=ps.stroke_point_set(self.setup,patch,uv,f"{PATCHES[patch]['object_name']} {PATCHES[patch]['face_name']}: {label}")
            ps.OUTPUT.mkdir(parents=True,exist_ok=True);out=ps.OUTPUT/f"{patch.replace('.','_')}_{label}.json";out.write_text(json.dumps(data,indent=2)+'\n')
            self.load_point_set(data,out);self.notice.setText(f'Loaded {len(uv)} points on {patch} into the queue (saved as {out.name}). Plan it as usual; it is a pen-up trace.')
        except Exception as error:self.notice.setText('No stroke made: '+str(error))
    def make_shape(self):
        try:self.make(ps.shape_points(self.face.currentData(),self.shape.currentText()),self.shape.currentText())
        except Exception as error:self.notice.setText('No stroke made: '+str(error))
    def make_file(self):
        path,_=QFileDialog.getOpenFileName(self,'Points on the face (u, v in mm)',str(Path.home()),'Points (*.json *.txt *.csv)')
        if not path:return
        try:self.make(ps.load_points(path),Path(path).stem)
        except Exception as error:self.notice.setText('No stroke made: '+str(error))
