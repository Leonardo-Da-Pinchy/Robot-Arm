"""On-demand bare-EE table teaching; captures feedback, never commands motors."""
import collections,json,time,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import xml.etree.ElementTree as ET
from python_qt_binding.QtCore import QTimer
from python_qt_binding.QtWidgets import QDialog,QVBoxLayout,QHBoxLayout,QLabel,QPushButton,QDoubleSpinBox,QCheckBox,QTableWidget,QTableWidgetItem
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker,MarkerArray
from geometry_msgs.msg import Point
from pinchy_bringup.control_contract import JOINTS
from .geometry import forward_kinematics
from . import table_plane as geometry


class TablePlaneDialog(QDialog):
    def __init__(self,node,parent=None):
        super().__init__(parent);self.node=node;self.model=None;self.root=None;self.samples=[];self.history=collections.deque(maxlen=100);self.safety='';self.document=None;self.request=None
        self.setWindowTitle('Teach table plane — bare EE contact face');layout=QVBoxLayout(self)
        self.notice=QLabel('Remove pen. Seat the flat face around the exit hole flush at 6–10 spread-out locations. Capture reads actual joint feedback; it never moves the arm.');self.notice.setWordWrap(True);layout.addWidget(self.notice)
        layout.addWidget(QLabel('Contact point in pen_holder_link (mm). CAD candidate: (0, −87, 18.8). Verify the actual face; spring motion changes this datum.'))
        row=QHBoxLayout();self.offset=[]
        for value in (0.,-87.,18.8):
            box=QDoubleSpinBox();box.setRange(-300,300);box.setDecimals(3);box.setValue(value);box.setSuffix(' mm');row.addWidget(box);box.valueChanged.connect(self.datum_changed);self.offset.append(box)
        layout.addLayout(row)
        self.verified=QCheckBox('Pen removed; I verified this point lies in the flat contact face and its seating/compression is repeatable');layout.addWidget(self.verified);self.verified.stateChanged.connect(self.datum_changed)
        self.horizontal=QCheckBox('Table parallel to robot base XY: average contact heights and replace the example floor');self.horizontal.setChecked(True);layout.addWidget(self.horizontal)
        row=QHBoxLayout();row.addWidget(QLabel('Maximum contact deviation from selected plane:'))
        self.tolerance=QDoubleSpinBox();self.tolerance.setRange(.1,20.);self.tolerance.setDecimals(2);self.tolerance.setSuffix(' mm');self.tolerance.setValue(6.);row.addWidget(self.tolerance);layout.addLayout(row)
        self.horizontal.toggled.connect(self.mode_changed);self.tolerance.valueChanged.connect(self.fit_changed)
        row=QHBoxLayout();self.buttons={}
        for name,fn in [('Capture contact',self.capture),('Remove last',self.remove),('Clear',self.clear),('Fit + preview',self.fit),('Save table fit',self.save),('Load saved fit',self.load),('Activate saved patch',self.activate)]:
            button=QPushButton(name);button.clicked.connect(fn);row.addWidget(button);self.buttons[name]=button
        layout.addLayout(row)
        self.table=QTableWidget(0,3);self.table.setHorizontalHeaderLabels(['X mm','Y mm','Z mm']);layout.addWidget(self.table)
        self.quality=QLabel('No fit. Table collision geometry changes only with Activate saved patch, after retracting and ending free drive.');self.quality.setWordWrap(True);layout.addWidget(self.quality)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscriptions=[node.create_subscription(String,'/robot_description',self.description,qos),node.create_subscription(JointState,'/joint_states',self.joints,10),node.create_subscription(String,'/arm_safety/status',lambda m:setattr(self,'safety',m.data),qos)]
        self.publisher=node.create_publisher(MarkerArray,'/pinchy_motion/table_plane_preview',qos)
        self.client=node.create_client(Trigger,'/pinchy_motion/activate_table_plane')
        self.timer=QTimer(self);self.timer.timeout.connect(self.refresh);self.timer.start(100);self.resize(1100,520);self.refresh()
    def description(self,message):
        if self.model is not None and self.model!=message.data:self.clear();self.history.clear();self.verified.setChecked(False)
        self.model=message.data;self.root=ET.fromstring(message.data)
    def joints(self,message):
        q=dict(zip(message.name,message.position))
        if all(n in q and math.isfinite(q[n]) for n in JOINTS):self.history.append((time.monotonic(),q))
    def datum_changed(self,*args):
        if self.samples:self.samples=[];self.table.setRowCount(0)
        self.document=None;self.quality.setText('Datum changed: capture fresh contacts before fitting.');self.clear_markers()
    def fit_changed(self,*args):
        self.document=None;self.clear_markers();self.quality.setText('Fit setting changed; refit existing raw contacts before saving.')
    def mode_changed(self,checked):
        self.tolerance.setValue(6. if checked else 2.);self.fit_changed()
    def contact(self):return dict(frame='pen_holder_link',xyz_m=[b.value()/1000 for b in self.offset],normal=[0.,-1.,0.],verified=self.verified.isChecked(),source='CAD front-face candidate; operator verified',spring_state='operator-confirmed repeatable contact')
    def profile_path(self):
        plugin=self.root.find('./ros2_control/hardware/plugin') if self.root is not None else None
        return geometry.default_path(plugin is not None and plugin.text=='pinchy_hardware/FeetechSystem')
    def healthy(self):
        plugin=self.root.find('./ros2_control/hardware/plugin') if self.root is not None else None
        hardware=plugin is not None and plugin.text=='pinchy_hardware/FeetechSystem'
        return (not hardware and not self.safety) or self.safety=='READY' or self.safety.startswith('FREE_DRIVE:')
    def stationary(self):
        now=time.monotonic();recent=[row for row in self.history if now-row[0]<.7]
        if len(recent)<5 or now-recent[-1][0]>.3 or recent[-1][0]-recent[0][0]<.4:return False
        return bool(np.max(np.ptp([[q[n] for n in JOINTS] for _,q in recent],axis=0))<=2*2*math.pi/4096+1e-9)
    def capture(self):
        try:
            if self.model is None or not self.verified.isChecked():raise ValueError('Verify the contact-face datum and remove the pen first')
            if not self.stationary():raise ValueError('Hold still for at least 0.4 seconds with fresh encoder feedback')
            if not self.healthy():raise ValueError('Wait for hardware safety status or resolve its fault before capturing')
            q=self.history[-1][1];transform=forward_kinematics(self.root,q,tip='pen_holder_link');contact=self.contact()
            point=transform[:3,3]+transform[:3,:3]@np.array(contact['xyz_m']);normal=transform[:3,:3]@np.array(contact['normal'])
            self.samples.append(dict(xyz_m=point.tolist(),normal_into_table=normal.tolist(),joint_positions_rad=q,timestamp_ns=self.node.get_clock().now().nanoseconds))
            if len(self.samples)>100:self.samples.pop();raise ValueError('At most 100 contacts')
            self.document=None;self.render();self.clear_markers();self.quality.setText(f'{len(self.samples)} contacts captured. Fit before saving. Flush contact is operator-confirmed, not force-detected.')
        except Exception as error:self.quality.setText(str(error))
    def render(self):
        self.table.setRowCount(len(self.samples))
        for i,sample in enumerate(self.samples):
            for j,value in enumerate(sample['xyz_m']):self.table.setItem(i,j,QTableWidgetItem(f'{value*1000:.3f}'))
    def remove(self):
        if self.samples:self.samples.pop()
        self.document=None;self.render();self.clear_markers()
    def clear(self):self.samples=[];self.document=None;self.table.setRowCount(0);self.clear_markers()
    def fit(self):
        try:
            self.document=geometry.profile(self.model,self.contact(),self.samples,self.tolerance.value()/1000,
                'base_parallel' if self.horizontal.isChecked() else 'free','workspace_floor' if self.horizontal.isChecked() else 'sampled_patch');self.preview();f=self.document['fit']
            self.quality.setText(f"{'Base-parallel average' if self.horizontal.isChecked() else 'Tilted fit'} at center Z={f['center_m'][2]*1000:.3f} mm: RMS {f['rms_m']*1000:.3f} mm; max {f['max_error_m']*1000:.3f} mm; normal {f['normal']}. Raw samples retained. Horizontal mode replaces the example floor across its existing footprint; actual table edges remain unmeasured.")
        except Exception as error:self.document=None;self.quality.setText(str(error))
    def clear_markers(self):
        if hasattr(self,'publisher'):self.publisher.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
    def preview(self):
        if self.document is None:return
        f=self.document['fit'];rotation=np.array(f['rotation']);m=Marker();m.header.frame_id='base_link';m.ns='table_plane';m.id=0;m.type=Marker.CUBE;m.action=Marker.ADD
        m.pose.position.x,m.pose.position.y,m.pose.position.z=f['center_m'];quat=Rotation.from_matrix(rotation).as_quat();m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w=quat
        m.scale.x,m.scale.y=f['size_xy_m'];m.scale.z=.001;m.color.r=.1;m.color.g=.7;m.color.b=1.;m.color.a=.35
        points=Marker();points.header.frame_id='base_link';points.ns='table_plane';points.id=1;points.type=Marker.SPHERE_LIST;points.action=Marker.ADD;points.pose.orientation.w=1.;points.scale.x=points.scale.y=points.scale.z=.004;points.color.r=1.;points.color.g=.5;points.color.a=1.
        points.points=[Point(x=p['xyz_m'][0],y=p['xyz_m'][1],z=p['xyz_m'][2]) for p in self.samples]
        arrow=Marker();arrow.header.frame_id='base_link';arrow.ns='table_plane';arrow.id=2;arrow.type=Marker.ARROW;arrow.action=Marker.ADD;arrow.pose.orientation.w=1.;arrow.scale.x=.003;arrow.scale.y=.007;arrow.color.g=1.;arrow.color.a=1.
        center=np.array(f['center_m']);end=center+.05*np.array(f['normal']);arrow.points=[Point(x=float(p[0]),y=float(p[1]),z=float(p[2])) for p in (center,end)]
        self.publisher.publish(MarkerArray(markers=[m,points,arrow]))
    def save(self):
        try:
            if self.document is None:raise ValueError('Fit and inspect the plane first')
            geometry.validate(self.document,self.model);geometry.save(self.profile_path(),self.document);self.quality.setText('Saved '+str(self.profile_path())+'. Retract clear, then activate explicitly; this does not move the arm.')
        except Exception as error:self.quality.setText(str(error))
    def load(self):
        try:
            data=geometry.validate(json.loads(self.profile_path().read_text()),self.model)
            for box,value in zip(self.offset,data['contact']['xyz_m']):box.setValue(value*1000)
            self.verified.setChecked(True);self.horizontal.setChecked(data.get('fit_mode','free')=='base_parallel');self.tolerance.setValue(data['fit_tolerance_m']*1000);self.samples=data['samples'];self.document=data;self.render();self.preview();self.quality.setText('Loaded matching saved plane. Activation is explicit; robot/table movement still requires reteaching.')
        except Exception as error:self.quality.setText(str(error))
    def activate(self):
        if self.request is not None:return
        if not self.client.service_is_ready():self.quality.setText('Motion server table activation unavailable');return
        self.request=self.client.call_async(Trigger.Request());self.request.add_done_callback(self.activated)
    def activated(self,future):
        self.request=None
        try:self.quality.setText(future.result().message)
        except Exception as error:self.quality.setText(str(error))
    def refresh(self):
        self.buttons['Capture contact'].setEnabled(self.model is not None and self.verified.isChecked() and self.stationary() and self.healthy())
        for key in ('Save table fit',):self.buttons[key].setEnabled(self.document is not None)
        self.buttons['Activate saved patch'].setEnabled(self.request is None and self.client.service_is_ready())
        if self.root is not None and self.history and time.monotonic()-self.history[-1][0]<.3:
            transform=forward_kinematics(self.root,self.history[-1][1],tip='pen_holder_link')
            point=transform[:3,3]+transform[:3,:3]@np.array(self.contact()['xyz_m'])
            marker=Marker();marker.header.frame_id='base_link';marker.ns='table_plane';marker.id=3;marker.type=Marker.SPHERE;marker.action=Marker.ADD;marker.pose.orientation.w=1.
            marker.pose.position.x,marker.pose.position.y,marker.pose.position.z=map(float,point)
            marker.scale.x=marker.scale.y=marker.scale.z=.005;marker.color.r=1.;marker.color.b=1.;marker.color.a=1.
            self.publisher.publish(MarkerArray(markers=[marker]))
    def closeEvent(self,event):
        self.timer.stop();self.clear_markers()
        for subscription in self.subscriptions:self.node.destroy_subscription(subscription)
        self.node.destroy_publisher(self.publisher);self.node.destroy_client(self.client);event.accept()


def open_table_plane(node,parent):
    dialog=getattr(parent,'table_plane_dialog',None)
    if dialog is None or not dialog.isVisible():parent.table_plane_dialog=TablePlaneDialog(node,parent)
    parent.table_plane_dialog.show();parent.table_plane_dialog.raise_()
