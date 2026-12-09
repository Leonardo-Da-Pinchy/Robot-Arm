"""Pickup setup window: intended RViz geometry, complete planning and explicit execution."""
import json,sys,time,uuid,os,xml.etree.ElementTree as ET
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker,MarkerArray
from moveit_msgs.msg import DisplayTrajectory,RobotState
from sensor_msgs.msg import JointState
from python_qt_binding.QtCore import QTimer,Qt
from python_qt_binding.QtGui import QColor,QBrush
from python_qt_binding.QtWidgets import QApplication,QWidget,QVBoxLayout,QHBoxLayout,QLabel,QComboBox,QDoubleSpinBox,QSpinBox,QCheckBox,QPushButton,QListWidget,QListWidgetItem,QScrollArea
from pinchy_motion_interfaces.srv import PlanJob
from pinchy_motion_interfaces.action import ExecutePlan
from .pickup import poses,normalize_pickup,insertion_axis,drop_pose
from .pickup_transit import defaults,ROOT
from .pen_handling import sequence
from .planning_progress import progress_text


def markers(root,settings,drop_height=None):
    top,bottom=poses(root,settings);probe=bottom.copy();probe[:3,3]-=insertion_axis(top,bottom)*settings['probe_span_m']
    labels=['Clear approach','Slow probe zone','Maximum insertion']
    from .rack_teaching import active_record
    record=active_record(root,settings['holder']);taught=record is not None
    if taught:labels[-1]='Taught maximum insertion'
    if record and record.get('planning_mode')=='top_vertical':
        from .rack_teaching import sample_pose
        saved_top=sample_pose(root,record['snapshots']['top'])
        labels[0]=f'Approach: {(top[2,3]-saved_top[2,3])*1000:.0f} mm above saved TOP'
        xy=record.get('world_xy_offset_m',[0.,0.])
        if any(xy):labels[0]+=f'; world XY offset ({xy[0]*1000:g}, {xy[1]*1000:g}) mm'
    offset=settings.get('seating_offset_m')
    if offset is None:offset=0. if taught else defaults().get('seating_offsets_m',{}).get(settings['holder'],0.)
    if offset:labels[-1]+=f' (nominal CAD seat +{offset*1000:.1f} mm)'
    if drop_height is not None:
        from .geometry import forward_kinematics
        from pinchy_bringup.control_contract import JOINTS
        hole=forward_kinematics(root,dict.fromkeys(JOINTS,0.),settings['holder']);top=drop_pose(root,settings['holder']);probe=top.copy();bottom=hole;labels=['Pickup approach / drop point','Release here: same pickup approach','Holder hole — reference only']
    points=[top[:3,3],probe[:3,3],bottom[:3,3]];result=[]
    for i,(a,b,color) in enumerate([(points[0],points[1],(.2,.6,1.)),(points[1],points[2],(1.,.6,.1))]):
        m=Marker();m.header.frame_id='base_link';m.ns='pickup_setup';m.id=i;m.type=Marker.LINE_STRIP;m.action=Marker.ADD;m.pose.orientation.w=1.;m.scale.x=.003;m.color.r,m.color.g,m.color.b=color;m.color.a=1.;m.points=[Point(x=float(p[0]),y=float(p[1]),z=float(p[2])) for p in (a,b)];result.append(m)
    for i,(p,label) in enumerate(zip(points,labels)):
        m=Marker();m.header.frame_id='base_link';m.ns='pickup_setup';m.id=i+2;m.type=Marker.TEXT_VIEW_FACING;m.action=Marker.ADD;m.pose.orientation.w=1.;m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,p+[.012,0,.004]);m.scale.z=.009;m.color.r=m.color.g=m.color.b=m.color.a=1.;m.text=label;result.append(m)
    m=Marker();m.header.frame_id='base_link';m.ns='pickup_setup';m.id=5;m.type=Marker.ARROW;m.action=Marker.ADD;m.pose.orientation.w=1.;m.scale.x=.004;m.scale.y=.008;m.scale.z=.01;m.color.g=m.color.a=1.;m.points=[Point(x=float(p[0]),y=float(p[1]),z=float(p[2])) for p in (points[0],points[0]+top[:3,2]*.025)];result.append(m)
    if settings['use_staging']:
        from .geometry import forward_kinematics
        from pinchy_bringup.control_contract import JOINTS
        stage=forward_kinematics(root,dict(zip(JOINTS,np.radians(settings['staging_joint_deg'] or defaults()['staging_joint_deg']))))
        m=Marker();m.header.frame_id='base_link';m.ns='pickup_setup';m.id=6;m.type=Marker.SPHERE;m.action=Marker.ADD;m.pose.orientation.w=1.;m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,stage[:3,3]);m.scale.x=m.scale.y=m.scale.z=.012;m.color.b=m.color.r=m.color.a=1.;result.append(m)
        m=Marker();m.header.frame_id='base_link';m.ns='pickup_setup';m.id=7;m.type=Marker.TEXT_VIEW_FACING;m.action=Marker.ADD;m.pose.orientation.w=1.;m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,stage[:3,3]+[0,0,.018]);m.scale.z=.01;m.color.r=m.color.g=m.color.b=m.color.a=1.;m.text='Joint staging: J5 = 0 deg';result.append(m)
    else:
        for i in (6,7):m=Marker();m.header.frame_id='base_link';m.ns='pickup_setup';m.id=i;m.action=Marker.DELETE;result.append(m)
    if drop_height is not None:
        # Hover and a possible falling-marker line, not a fictitious commanded
        # vertical arm approach. Actual motion comes from the planned-step path.
        result[0].action=Marker.DELETE;result[2].action=Marker.DELETE
    return MarkerArray(markers=result)


class PickupSetup(QWidget):
    def __init__(self,node):
        super().__init__();self.node=node;self.executor=SingleThreadedExecutor(context=node.context);self.executor.add_node(node)
        self.root=None;self.hardware=False;self.status={};self.status_at=0.;self.plan_id='';self.preview_trajectory=None;self.busy=False;self.executing=False;self.generation=0;self.marker_at=0.
        self.flow_id=uuid.uuid4().hex;self.cursor=0;self.completed=set();self.failed_index=None;self.needs_reset=False;self.planned_index=None
        self.setWindowTitle('Pinchy pickup setup');layout=QVBoxLayout(self)
        self.banner=QLabel('Waiting for robot model. Opening this window never moves the arm.');self.banner.setWordWrap(True);layout.addWidget(self.banner)
        row=QHBoxLayout();self.action=QComboBox()
        for label,value in [('Pick up marker','pickup'),('Return / drop marker','return'),('Change marker','change')]:self.action.addItem(label,value)
        self.held=QComboBox();self.held.addItem('Held marker: Unknown — choose',-1);self.held.addItem('Gripper empty',0)
        for i in (1,2,3):self.held.addItem('Holding marker '+str(i),i)
        row.addWidget(self.action);row.addWidget(self.held);layout.addLayout(row)
        row=QHBoxLayout();self.holder=QComboBox()
        for i in (1,2,3):self.holder.addItem('Pen holder '+str(i),'pen_hole_'+str(i))
        self.target_label=QLabel('Pickup target');row.addWidget(self.target_label);row.addWidget(self.holder);self.cycles=QSpinBox();self.cycles.setRange(1,3);self.cycles.setValue(1);self.cycles_label=QLabel('Seating touches');row.addWidget(self.cycles_label);row.addWidget(self.cycles);layout.addLayout(row)
        self.advanced=QScrollArea();advanced_content=QWidget();advanced_layout=QVBoxLayout(advanced_content);self.advanced.setWidget(advanced_content);self.advanced.setWidgetResizable(True);self.advanced.setMaximumHeight(240);self.advanced_button=QPushButton('Show pickup / staging settings');self.advanced_button.clicked.connect(lambda:self.advanced.setVisible(not self.advanced.isVisible()));layout.addWidget(self.advanced_button);layout.addWidget(self.advanced);self.advanced.hide()
        self.controls={}
        for key,title,value,low,high in [('clearance_m','Approach clearance (mm)',60,50,150),('insertion_m','Maximum insertion (mm)',60,1,100),('speed_m_s','Insertion / extraction speed (mm/s)',4,.1,4),('probe_span_m','Slow probe corridor (mm)',3,1,5),('backoff_m','Maximum unload distance (mm)',1,.2,2),('probe_speed_m_s','Probe speed (mm/s)',.5,.1,1),('repeatability_m','Allowed seating variation (mm)',.3,.1,1)]:
            row=QHBoxLayout();row.addWidget(QLabel(title));box=QDoubleSpinBox();box.setDecimals(2);box.setRange(low,high);box.setValue(value);row.addWidget(box);advanced_layout.addLayout(row);self.controls[key]=box;box.valueChanged.connect(self.invalidate)
        self.verify=QCheckBox('Extra calibration: pressure check after gripping');self.verify.setChecked(False);self.verify.stateChanged.connect(self.invalidate);advanced_layout.addWidget(self.verify)
        config=defaults();row=QHBoxLayout();self.staged=QCheckBox('Use saved rack staging before / after handling');self.staged.setChecked(True);self.staged.stateChanged.connect(self.invalidate);row.addWidget(self.staged)
        self.table_clearance=QDoubleSpinBox();self.table_clearance.setRange(150,450);self.table_clearance.setValue(config['clearance_height_m']*1000);self.table_clearance.valueChanged.connect(self.invalidate);row.addWidget(QLabel('Staging clearance above table (mm)'));row.addWidget(self.table_clearance);advanced_layout.addLayout(row)
        row=QHBoxLayout();self.stage_joints=[]
        for i,value in enumerate(config['staging_joint_deg']):
            row.addWidget(QLabel('J'+str(i+1)+' °'));box=QDoubleSpinBox();box.setDecimals(4);box.setRange(-200,200);box.setValue(value);box.valueChanged.connect(self.invalidate);box.setEnabled(i!=4);row.addWidget(box);self.stage_joints.append(box)
        self.save_stage=QPushButton('Save staging settings');self.save_stage.clicked.connect(self.save_staging);row.addWidget(self.save_stage);advanced_layout.addLayout(row)
        self.confirm=QCheckBox('Confirm physical execution of the highlighted step');layout.addWidget(self.confirm)
        self.sequence=QLabel('Lift vertically → level at clearance → joint-line to staging (J5=0°) → rack approach → open → insertion/probes → grip → loading check → extract → joint-line back to staging.\nThe rack must support the pen during the loading check.');self.sequence.setWordWrap(True);layout.addWidget(self.sequence)
        self.sensor=QLabel('Pressure: waiting');layout.addWidget(self.sensor)
        row=QHBoxLayout();self.drop_height=QDoubleSpinBox();self.drop_height.setRange(10,50);self.drop_height.setValue(config.get('drop_height_m',.03)*1000);self.drop_height.setSuffix(' mm above hole opening');self.drop_height.valueChanged.connect(self.invalidate);self.drop_height.hide();row.addWidget(QLabel('Drop point: same as each holder’s pickup approach'))
        self.reset_button=QPushButton('Reset routine / confirm inventory again');self.reset_button.clicked.connect(self.reset_routine);row.addWidget(self.reset_button);layout.addLayout(row)
        self.inventory=QLabel('Server inventory: unknown until operator confirmation');layout.addWidget(self.inventory)
        self.steps=QListWidget();self.steps.setMaximumHeight(220);self.steps.setSelectionMode(QListWidget.NoSelection);layout.addWidget(self.steps)
        self.step_detail=QLabel('Choose the actual held marker, then plan the first confirmation step.');self.step_detail.setWordWrap(True);layout.addWidget(self.step_detail)
        self.progress=QLabel('');self.progress.setWordWrap(True);layout.addWidget(self.progress)
        row=QHBoxLayout();self.show_button=QPushButton('Show intended geometry in RViz');self.show_button.clicked.connect(self.show_geometry);self.plan_button=QPushButton('Plan next step');self.plan_button.clicked.connect(self.plan);self.execute_button=QPushButton('Execute highlighted step');self.execute_button.clicked.connect(self.execute);self.run_all_button=QPushButton('Run all remaining steps');self.run_all_button.setToolTip('Plans and executes every remaining step in order, including the visual confirmation steps, until one fails or you press Stop.');self.run_all_button.clicked.connect(self.run_all);self.auto=False;self.stop_button=QPushButton('Stop / hold');self.stop_button.clicked.connect(self.stop)
        for b in [self.show_button,self.plan_button,self.execute_button,self.run_all_button,self.stop_button]:row.addWidget(b)
        self.replay_button=QPushButton('Replay this step in RViz (no motor commands)');self.replay_button.clicked.connect(self.replay);layout.addLayout(row);layout.addWidget(self.replay_button)
        self.notice=QLabel('Plan and review each step, then confirm physical execution. Live sensor, collision and joint-limit checks remain enforced.');self.notice.setWordWrap(True);layout.addWidget(self.notice)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher=node.create_publisher(MarkerArray,'/pinchy_motion/path_preview',qos)
        self.animation=node.create_publisher(DisplayTrajectory,'/display_planned_path',qos)
        node.create_subscription(String,'/robot_description',self.model,qos);node.create_subscription(String,'/pinchy_motion/status',self.on_status,qos)
        self.planner=node.create_client(PlanJob,'/pinchy_motion/plan_job');self.execution=ActionClient(node,ExecutePlan,'/pinchy_motion/execute_plan');self.stopper=node.create_client(Trigger,'/pinchy_motion/stop')
        self.holder.currentIndexChanged.connect(self.invalidate);self.cycles.valueChanged.connect(self.invalidate);self.action.currentIndexChanged.connect(self.invalidate);self.held.currentIndexChanged.connect(self.invalidate)
        self.holder.currentIndexChanged.connect(self.load_teaching_defaults)
        self.render_steps();self.sequence.setText('Each row is one attended step. Motion, servo commands, sensor stops and visual confirmations are separate. Return releases above the hole; it does not seat the pen.')
        self.timer=QTimer();self.timer.timeout.connect(self.tick);self.timer.start(30);self.resize(1100,760)
    def settings(self):
        from .rack_teaching import default_depth
        values={k:b.value()/1000 for k,b in self.controls.items()};depth=default_depth(self.holder.currentData())
        if depth is not None:
            for k in ('clearance_m','insertion_m'):
                if abs(values[k]-depth)<=.0000051:values[k]=depth
        return normalize_pickup(dict(holder=self.holder.currentData(),**values,calibration_cycles=self.cycles.value(),stop_on_contact=True,require_contact=True,post_grip_check=self.verify.isChecked(),use_staging=self.staged.isChecked(),clearance_height_m=self.table_clearance.value()/1000,staging_joint_deg=[b.value() for b in self.stage_joints]))
    def load_teaching_defaults(self,*unused):
        from .rack_teaching import active_record,review,default_depth
        if self.root is None or self.busy:return
        try:
            record=active_record(self.root,self.holder.currentData())
            box=self.controls['clearance_m'];box.blockSignals(True);box.setMinimum(1. if record is not None else 50.);box.blockSignals(False)
            if record is None:return
            depth=default_depth(self.holder.currentData())
            for k in ('clearance_m','insertion_m'):
                box=self.controls[k];box.blockSignals(True);box.setValue(depth*1000);box.blockSignals(False)
            self.render_steps();self.show_geometry()
        except (ValueError,KeyError) as error:self.notice.setText(str(error))
    def save_staging(self):
        if self.busy:return
        try:
            d=self.settings();config=defaults();config.update(clearance_height_m=d['clearance_height_m'],staging_joint_deg=d['staging_joint_deg'],drop_height_m=self.drop_height.value()/1000,physical_pose_verified=False)
            path=ROOT/'calibration/pickup_transit.json';temporary=path.with_suffix('.tmp');temporary.write_text(json.dumps(config,indent=2,allow_nan=False)+'\n');os.replace(temporary,path)
            self.notice.setText('Saved staging settings; this does not qualify physical pickup or move the arm.')
        except Exception as e:self.notice.setText(str(e))
    def document(self):
        return dict(schema_version=2,job_id='handling-'+self.flow_id,name='Attended pen handling',steps=[dict(step_id='step-'+str(self.cursor),name='Pen handling step '+str(self.cursor+1),kind='pen_handling',handling=self.spec())])
    def spec(self,preview=False):
        held=self.held.currentData()
        if held<0:
            if not preview:raise ValueError('Choose Empty or the actually held marker before confirming inventory')
            held=1 if self.action.currentData()=='return' else 0
        return dict(session_id=self.flow_id,index=self.cursor,action=self.action.currentData(),target_holder=self.holder.currentData(),declared_held=held,settings=self.settings(),drop_height_m=self.drop_height.value()/1000)
    def render_steps(self):
        self.steps.clear()
        try:rows=sequence(self.spec(preview=True))
        except ValueError as error:self.step_detail.setText(str(error));return
        for i,row in enumerate(rows):
            prefix='✓ ' if i in self.completed else 'FAILED ' if i==self.failed_index else 'NEXT → ' if i==self.cursor else '   '
            kind=row['kind'];category='Confirmation' if kind.startswith('confirm_') else 'Gripper' if kind in ('open','grip','drop') else 'Sensor reading' if kind=='baseline' else 'Sensor-stopped motion' if kind in ('touch','unload','post_touch','post_unload') else 'Wait' if kind=='drop_wait' else 'Motion'
            item=QListWidgetItem(prefix+str(i+1)+'. '+row['title']+' — '+category)
            if i in self.completed:item.setForeground(QBrush(QColor('#208040')))
            if i==self.cursor:item.setBackground(QBrush(QColor('#ffe49a')));item.setForeground(QBrush(QColor('#101010')));font=item.font();font.setBold(True);item.setFont(font)
            if i==self.failed_index:item.setForeground(QBrush(QColor('#b00020')))
            self.steps.addItem(item)
        if self.cursor<len(rows):self.steps.scrollToItem(self.steps.item(self.cursor));self.step_detail.setText('Next: '+rows[self.cursor]['title']+' — '+rows[self.cursor]['detail'])
        else:self.step_detail.setText('Routine complete. Inventory reflects your last visual confirmation.')
    def reset_routine(self):
        if self.busy:return
        if self.cursor>0 or self.needs_reset:
            self.held.blockSignals(True);self.held.setCurrentIndex(0);self.held.blockSignals(False)
        self.auto=False;self.flow_id=uuid.uuid4().hex;self.cursor=0;self.completed.clear();self.failed_index=None;self.needs_reset=False;self.planned_index=None;self.plan_id='';self.preview_trajectory=None;self.generation+=1;self.render_steps()
    def model(self,message):
        if self.root is not None:return
        self.root=ET.fromstring(message.data);plugin=self.root.find('ros2_control/hardware/plugin');self.hardware=plugin is not None and plugin.text=='pinchy_hardware/FeetechSystem';self.confirm.setVisible(self.hardware);self.load_teaching_defaults();self.show_geometry()
    def on_status(self,message):self.status=json.loads(message.data);self.status_at=time.monotonic()
    def invalidate(self,*args):
        if not hasattr(self,'steps'):return
        self.reset_routine()
        if self.root is not None and not self.busy:self.show_geometry()
    def show_geometry(self):
        try:
            if self.root is None:raise ValueError('Waiting for robot model')
            self.publisher.publish(self.geometry());self.marker_at=time.monotonic()
            self.notice.setText('Intended geometry shown. Plan next step checks only the highlighted operation; no motor command sent.')
        except Exception as e:self.notice.setText(str(e))
    def geometry(self):
        d=self.settings();held=self.held.currentData();rows=sequence(self.spec(preview=True));row=rows[min(self.cursor,len(rows)-1)];d['holder']=row['holder'] or ('pen_hole_'+str(held) if held>0 and self.action.currentData()!='pickup' else d['holder'])
        returning=self.action.currentData()=='return' or (self.action.currentData()=='change' and held>0 and d['holder']=='pen_hole_'+str(held) and d['holder']!=self.holder.currentData())
        return markers(self.root,d,self.drop_height.value()/1000 if returning else None)
    def run_all(self):
        if self.busy or self.needs_reset or self.hardware and not self.confirm.isChecked():return
        self.auto=True;self.plan()
        if not self.busy:self.auto=False
    def plan(self):
        if self.busy or self.needs_reset:return
        try:
            if not self.planner.service_is_ready():raise ValueError('Shared motion planning server unavailable')
            rows=sequence(self.spec())
            if self.cursor>=len(rows):raise ValueError('Routine is complete; reset to begin another')
            request=PlanJob.Request(job_json=json.dumps(self.document()));self.plan_id='';self.preview_trajectory=None;self.busy=True;self.planned_index=self.cursor;self.generation+=1;generation=self.generation;self.notice.setText('Planning only step '+str(self.cursor+1)+': '+rows[self.cursor]['title'])
            self.failed_index=None;self.render_steps()
            self.planner.call_async(request).add_done_callback(lambda f:self.planned(f,generation))
        except Exception as e:self.busy=False;self.notice.setText(str(e))
    def planned(self,future,generation):
        if generation!=self.generation:return
        self.busy=False
        try:
            result=future.result();self.plan_id=result.plan_id if result.success and all(r.get('execution_qualified',True) for r in json.loads(getattr(result,'steps_report_json','[]') or '[]')) else '';self.notice.setText(result.message)
            self.preview_trajectory=getattr(result,'trajectory',None) if result.success else None
            self.failed_index=None if result.success else self.cursor;self.render_steps()
            if self.auto:
                if self.plan_id:self.execute()
                if not self.executing:self.auto=False
        except Exception as e:self.auto=False;self.notice.setText(str(e))
    def replay(self):
        trajectory=self.preview_trajectory
        if self.busy or trajectory is None or not trajectory.joint_trajectory.points:return
        joints=trajectory.joint_trajectory
        state=RobotState(joint_state=JointState(name=list(joints.joint_names),position=list(joints.points[0].positions)))
        self.animation.publish(DisplayTrajectory(model_id=self.root.get('name') if self.root is not None else '',trajectory_start=state,trajectory=[trajectory]))
        self.notice.setText('RViz playback of this step only. Sensor steps show maximum travel; actual contact can stop earlier. Servo/confirmation steps have no arm animation.')
    def execute(self):
        if self.busy or self.needs_reset or self.planned_index!=self.cursor or not self.plan_id or self.hardware and not self.confirm.isChecked():return
        token=self.plan_id;self.plan_id='';self.busy=self.executing=True
        self.execution.send_goal_async(ExecutePlan.Goal(plan_id=token,hardware_confirmed=self.hardware)).add_done_callback(self.accepted)
    def accepted(self,future):
        try:
            handle=future.result()
            if not handle.accepted:raise ValueError('Preview expired or execution rejected; plan again')
            handle.get_result_async().add_done_callback(self.finished)
        except Exception as e:self.busy=self.executing=self.auto=False;self.notice.setText(str(e))
    def finished(self,future):
        self.busy=self.executing=False
        try:
            result=future.result().result;self.notice.setText(result.message)
            if result.success:self.completed.add(self.cursor);self.cursor+=1;self.failed_index=None;self.preview_trajectory=None;self.planned_index=None
            else:self.failed_index=self.cursor;self.needs_reset=True;self.auto=False
            self.render_steps()
            if self.auto:
                if self.cursor<self.steps.count():self.plan()
                if not self.busy:self.auto=False
        except Exception as e:self.auto=False;self.notice.setText(str(e))
    def stop(self):
        self.auto=False;self.plan_id='';self.needs_reset=True;self.generation+=1
        if not self.stopper.service_is_ready():self.notice.setText('Shared Stop unavailable; use main controls');return
        self.stopper.call_async(Trigger.Request()).add_done_callback(lambda f:self.notice.setText(f.result().message))
        if not self.executing:self.busy=False
    def reload_changed_teaching(self):
        """Pick up rack points saved by pickup_teach/fine_teach while this window is open."""
        now=time.monotonic()
        if now-getattr(self,'teaching_checked',0.)<1.:return
        self.teaching_checked=now
        from .rack_teaching import PATH
        try:stamp=PATH.stat().st_mtime_ns
        except OSError:stamp=None
        if not hasattr(self,'teaching_stamp'):self.teaching_stamp=stamp
        elif stamp!=self.teaching_stamp and not self.busy and self.root is not None:
            self.teaching_stamp=stamp;self.reset_routine();self.notice.setText('Saved rack points changed: reloaded this holder and reset the routine.');self.load_teaching_defaults()
    def tick(self):
        self.reload_changed_teaching()
        self.executor.spin_once(timeout_sec=0);fresh=time.monotonic()-self.status_at<1.;ready=fresh and self.status.get('ready',False)
        self.banner.setText(('Waiting for robot model' if self.root is None else 'REAL hardware' if self.hardware else 'MOCK')+' | '+str(self.status.get('stage','waiting'))+' | '+str(self.status.get('reason','')))
        force=self.status.get('force_sensor',{});v=force.get('filtered_voltage_v');self.sensor.setText('Pressure: '+(f'{v:.3f} V | ' if isinstance(v,(int,float)) else '')+str(force.get('state','unavailable')))
        inventory=self.status.get('pen_handling',{}).get('inventory',{});held=inventory.get('held');self.inventory.setText('Server inventory: '+('Unknown' if held is None else 'Empty' if held==0 else 'Marker '+str(held))+' | '+str(inventory.get('source','awaiting confirmation')))
        session=self.status.get('pen_handling',{}).get('session') or {}
        if session.get('id')==self.flow_id and session.get('invalid') and not self.needs_reset:
            self.needs_reset=True;self.plan_id='';self.failed_index=self.cursor;self.render_steps();self.notice.setText('Routine invalidated by Stop/error or an external gripper command. Reset and confirm the actual held marker.')
        progress=self.status.get('planning_progress') or {};self.progress.setText(progress_text(progress) if self.busy and progress.get('active') else 'Executing highlighted step…' if self.executing else '')
        for b in self.controls.values():b.setEnabled(not self.busy)
        for b in [self.cycles,self.holder,self.verify,self.show_button,self.staged,self.table_clearance,self.save_stage,self.action,self.held,self.drop_height,self.reset_button,self.advanced_button,*self.stage_joints]:b.setEnabled(not self.busy)
        self.staged.setChecked(True);self.staged.setEnabled(False)
        self.stage_joints[4].setEnabled(False)
        returning=self.action.currentData()=='return';self.holder.setVisible(not returning);self.cycles.setVisible(not returning);self.cycles_label.setVisible(not returning)
        self.target_label.setText(('Return slot: '+('choose held marker above' if self.held.currentData()<1 else 'marker '+str(self.held.currentData()))) if returning else 'Pickup target')
        self.plan_button.setEnabled(ready and not self.busy and not self.needs_reset and self.held.currentData()>=0 and self.cursor<self.steps.count());self.execute_button.setEnabled(ready and not self.busy and not self.needs_reset and self.planned_index==self.cursor and bool(self.plan_id) and (not self.hardware or self.confirm.isChecked()))
        self.run_all_button.setEnabled(self.plan_button.isEnabled() and (not self.hardware or self.confirm.isChecked()));self.run_all_button.setText('Running all steps…' if self.auto else 'Run all remaining steps')
        self.replay_button.setEnabled(not self.busy and self.preview_trajectory is not None)
        if self.root is not None and time.monotonic()-self.marker_at>1.:
            try:self.publisher.publish(self.geometry());self.marker_at=time.monotonic()
            except ValueError:pass
    def closeEvent(self,event):
        if self.busy:self.stop();event.ignore();return
        self.timer.stop();deletions=[]
        for i in range(8):m=Marker();m.header.frame_id='base_link';m.ns='pickup_setup';m.id=i;m.action=Marker.DELETE;deletions.append(m)
        self.publisher.publish(MarkerArray(markers=deletions));event.accept()


def main():
    rclpy.init();app=QApplication(sys.argv[:1]);node=rclpy.create_node('pinchy_pickup_setup');window=PickupSetup(node);window.show()
    try:return app.exec_()
    finally:window.timer.stop();window.executor.shutdown();node.destroy_node();rclpy.try_shutdown()
