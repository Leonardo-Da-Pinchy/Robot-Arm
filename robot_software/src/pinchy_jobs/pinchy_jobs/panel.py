"""Separate job window; shared MoveIt preview, controller, Stop and recovery."""
import copy,json,math,signal,sys,time,uuid,os,threading,queue
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from pinchy_bringup.free_drive_controls import FreeDriveControls
from rclpy.qos import QoSProfile,DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from ament_index_python.packages import get_package_share_directory
from python_qt_binding.QtCore import Qt,QTimer
from python_qt_binding.QtWidgets import (QApplication,QWidget,QVBoxLayout,QHBoxLayout,QLabel,QPushButton,QDoubleSpinBox,QCheckBox,QListWidget,
    QTableWidget,QTableWidgetItem,QHeaderView,QFileDialog,QProgressBar,QComboBox,QDialog,QInputDialog)
from std_msgs.msg import String
from std_srvs.srv import Trigger
from pinchy_motion_interfaces.srv import PlanJob,GrabberCommand
from pinchy_motion_interfaces.action import ExecutePlan
from pinchy_motion import job_files,point_sets
from pinchy_motion.planning_progress import progress_text
from pinchy_motion.capped_spin import track,apply_cap
from pinchy_bringup.control_contract import MAX_SPEED,MAX_ACCELERATION,MAX_TCP_SPEED,MAX_TCP_ACCELERATION


class JobPanel(QWidget):
    def __init__(self,node):
        super().__init__();self.node=node;self.hardware=node.declare_parameter('hardware',False).value
        self.executor=SingleThreadedExecutor(context=node.context);self.executor.add_node(node)
        self.job=dict(schema_version=1,job_id='job-'+uuid.uuid4().hex[:12],name='Untitled local job',steps=[])
        from .library import Library
        self.library=Library();self.library_active=None;self.library_rendering=False;self.import_results=queue.Queue();self.fetching=False
        self.status={};self.status_at=0.;self.grabber_status={};self.busy=False;self.executing=False;self.plan_id='';self.generation=0;self.rendering=False;self.selected=-1;self.goal=None
        self.setWindowTitle('Pinchy jobs — '+('REAL hardware' if self.hardware else 'MOCK'));layout=QVBoxLayout(self)
        catalog=QHBoxLayout();self.job_selector=QComboBox();self.job_selector.addItem('Complete jobs / runs…',None);self.job_selector.currentIndexChanged.connect(self.select_job)
        catalog.addWidget(self.job_selector)
        self.new_job_button=QPushButton('New run');self.new_job_button.clicked.connect(self.new_job);catalog.addWidget(self.new_job_button)
        self.fetch_button=QPushButton('Fetch HTTPS jobs');self.fetch_button.clicked.connect(self.fetch_remote);catalog.addWidget(self.fetch_button);layout.addLayout(catalog)
        from .inbox_panel import InboxControls
        self.inbox_controls=InboxControls(self);layout.addWidget(self.inbox_controls)
        self.banner=QLabel('Waiting for shared robot/planner/controller');layout.addWidget(self.banner)
        self.current=QLabel('Current pose and TCP speed: waiting');self.current.setWordWrap(True);layout.addWidget(self.current)
        self.physical=QCheckBox('Confirm physical execution and grabber commands');self.physical.setVisible(self.hardware);layout.addWidget(self.physical)
        settings=QHBoxLayout();self.speed=self.spin(60,.1,math.degrees(MAX_SPEED),' °/s joint max');self.acceleration=self.spin(180,.1,math.degrees(MAX_ACCELERATION),' °/s² joint max')
        self.range=QCheckBox('TCP speed range');self.range.setChecked(True);self.minimum=self.spin(4,1,MAX_TCP_SPEED*1000,' mm/s min');self.maximum=self.spin(18,1,MAX_TCP_SPEED*1000,' mm/s max');self.tcp_acceleration=self.spin(80,1,MAX_TCP_ACCELERATION*1000,' mm/s² TCP')
        for w in (self.speed,self.acceleration,self.range,self.minimum,self.maximum,self.tcp_acceleration):settings.addWidget(w)
        layout.addLayout(settings)
        track(self.speed);track(self.acceleration)
        for w in (self.speed,self.acceleration,self.minimum,self.maximum,self.tcp_acceleration):w.valueChanged.connect(self.invalidate)
        self.range.stateChanged.connect(self.invalidate)
        buttons=QHBoxLayout();self.edit_buttons=[]
        for text,fn in [('Load job',self.load),('Save job',self.save),('Add point-set step',self.add_file),('Remove step',self.remove_step),('Up',lambda:self.move_step(-1)),('Down',lambda:self.move_step(1)),('Joint bounds',self.show_bounds)]:
            b=QPushButton(text);b.clicked.connect(fn);buttons.addWidget(b);self.edit_buttons.append(b)
        layout.addLayout(buttons)
        examples=QHBoxLayout();self.examples=QComboBox();self.examples.addItem('Example jobs…','')
        for p in sorted((Path(get_package_share_directory('pinchy_jobs'))/'examples').glob('*.json')):self.examples.addItem(json.loads(p.read_text()).get('name',p.stem),str(p))
        b=QPushButton('Load example');b.clicked.connect(lambda:self.load_path(self.examples.currentData()) if self.examples.currentData() else None);self.edit_buttons.append(b);examples.addWidget(self.examples);examples.addWidget(b);layout.addLayout(examples)
        self.steps=QListWidget();self.steps.setMaximumHeight(130);self.steps.currentRowChanged.connect(self.select_step);layout.addWidget(self.steps)
        self.poses=QTableWidget(0,7);self.poses.setHorizontalHeaderLabels(['X m','Y m','Z m','Roll °','Pitch °','Yaw °','Contact']);self.poses.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch);self.poses.itemChanged.connect(self.pose_edited);layout.addWidget(self.poses)
        points=QHBoxLayout()
        for text,fn in [('Append current pose',self.append_current),('Remove selected point',self.remove_point)]:
            b=QPushButton(text);b.clicked.connect(fn);points.addWidget(b);self.edit_buttons.append(b)
        self.kind=QComboBox();self.kind.addItem('Drawing stroke','stroke');self.kind.addItem('Pen-up move / lift','pen_up');self.kind.currentIndexChanged.connect(self.kind_changed);points.addWidget(self.kind)
        self.pressure_mode=QComboBox();self.pressure_mode.addItem('Pressure: monitor only','monitor');self.pressure_mode.addItem('Pressure: stop on stale/high signal','supervise');self.pressure_mode.addItem('Automatic paper contact and pressure','regulate');self.pressure_mode.currentIndexChanged.connect(self.pressure_changed);points.addWidget(self.pressure_mode);layout.addLayout(points)
        tilt_row=QHBoxLayout();tilt_row.addWidget(QLabel('Drag tilt'))
        self.drag_tilt=self.spin(0.,0.,15.,' °');self.drag_tilt.setDecimals(1)
        self.drag_tilt.setToolTip('Selected stroke only: barrel leads, nib trails along travel. 0° keeps the supplied normals. Requires pen-direction mode and a pen-up stroke approach.')
        self.drag_tilt.valueChanged.connect(self.tilt_changed);tilt_row.addWidget(self.drag_tilt);layout.addLayout(tilt_row)
        operations=QHBoxLayout();self.holder=QComboBox()
        for i in (1,2,3):self.holder.addItem('Holder '+str(i),'pen_hole_'+str(i))
        operations.addWidget(self.holder)
        for title,kind in [('Add pickup','pickup'),('Add grab','grab'),('Add release','release'),('Add wait','wait')]:
            b=QPushButton(title);b.clicked.connect(lambda checked=False,k=kind:self.add_operation(k));operations.addWidget(b);self.edit_buttons.append(b)
        layout.addLayout(operations)
        self.force_info=QLabel('Pressure: waiting for sensor');self.force_info.setWordWrap(True);layout.addWidget(self.force_info)
        self.notes=QLabel('A job is one complete run, with ordered strokes, pickups and gripper actions.');self.notes.setWordWrap(True);layout.addWidget(self.notes)
        self.grabber_info=QLabel('Grabber: waiting');layout.addWidget(self.grabber_info)
        actions=QHBoxLayout();self.plan_button=QPushButton('Plan complete job');self.plan_button.clicked.connect(self.plan)
        self.execute_button=QPushButton('Execute previewed job');self.execute_button.clicked.connect(self.execute)
        stop=QPushButton('Stop / hold');stop.clicked.connect(self.stop);recover=QPushButton('Recover / hold');recover.clicked.connect(lambda:self.stop(True))
        for b in (self.plan_button,self.execute_button,stop,recover):actions.addWidget(b)
        self.grab_button=QPushButton('Grab');self.grab_button.clicked.connect(lambda:self.command_grabber('grab'));self.release_button=QPushButton('Release');self.release_button.clicked.connect(lambda:self.command_grabber('release'))
        actions.addWidget(self.grab_button);actions.addWidget(self.release_button);layout.addLayout(actions)
        self.notice=QLabel('Load a job or add saved point sets, then Plan.');self.notice.setWordWrap(True);layout.addWidget(self.notice)
        self.progress=QProgressBar();self.progress.setRange(0,100);layout.addWidget(self.progress)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String,'/pinchy_motion/status',self.on_status,qos)
        node.create_subscription(String,'/pinchy_grabber/status',lambda m:setattr(self,'grabber_status',json.loads(m.data)),qos)
        self.planner=node.create_client(PlanJob,'/pinchy_motion/plan_job');self.stopper=node.create_client(Trigger,'/pinchy_motion/stop');self.recover=node.create_client(Trigger,'/pinchy_motion/recover')
        self.grabber=node.create_client(GrabberCommand,'/pinchy_grabber/command');self.execution=ActionClient(node,ExecutePlan,'/pinchy_motion/execute_plan')
        self.free_drive_controls=FreeDriveControls(node,self.hardware,blocked=lambda:self.busy or self.executing or self.grabber_status.get('grab_pending',False),invalidate=self.invalidate,parent=self)
        layout.addWidget(self.free_drive_controls)
        self.table_plane_button=QPushButton('Table plane…');self.table_plane_button.clicked.connect(self.open_table_plane);layout.addWidget(self.table_plane_button)
        self.timer=QTimer();self.timer.timeout.connect(self.tick);self.timer.start(30);self.resize(1200,950)

    def refresh_library(self):
        self.library_rendering=True;self.job_selector.clear();self.job_selector.addItem('Complete jobs / runs…',None)
        for identity,job in self.library.jobs.items():self.job_selector.addItem(job['name']+' — '+self.library.states[identity],identity)
        self.job_selector.setCurrentIndex(self.job_selector.findData(self.library_active));self.library_rendering=False

    def select_job(self,index):
        if self.library_rendering or self.busy:return
        identity=self.job_selector.itemData(index)
        if not identity or identity==self.library_active:return
        try:
            if self.job['steps']:self.library.put(self.document())
            self.job=self.library.get(identity);self.library_active=identity;self.selected=-1;self.apply_job_settings();self.refresh_steps();self.invalidate();self.notice.setText('Selected complete run. Plan before executing.');self.refresh_library()
        except Exception as e:self.notice.setText(str(e))

    def new_job(self):
        if self.busy:return
        try:
            if self.job['steps']:self.library.put(self.document())
            self.job=dict(schema_version=2,job_id='job-'+uuid.uuid4().hex[:12],name='Untitled run',steps=[]);self.library_active=None;self.selected=-1;self.refresh_steps();self.invalidate();self.refresh_library()
        except Exception as e:self.notice.setText(str(e))

    def add_operation(self,kind):
        if self.busy:return
        try:
            self.sync_poses();step=dict(step_id=uuid.uuid4().hex[:12],name=kind.title(),kind=kind)
            if kind=='pickup':
                from pinchy_motion.pickup_transit import defaults
                transit=defaults();step['pickup']=dict(holder=self.holder.currentData(),use_staging=True,clearance_height_m=transit['clearance_height_m'],staging_joint_deg=transit['staging_joint_deg']);step['name']='Pickup '+self.holder.currentText()
            if kind=='wait':step['duration_s']=1.
            self.job['schema_version']=2;self.job['steps'].append(step);self.refresh_steps();self.steps.setCurrentRow(len(self.job['steps'])-1);self.invalidate()
        except Exception as e:self.notice.setText(str(e))

    def fetch_remote(self):
        if self.busy:return
        endpoint,ok=QInputDialog.getText(self,'Read-only HTTPS import','Job index URL:',text=os.environ.get('PINCHY_JOB_ENDPOINT',''))
        if not ok or not endpoint:return
        self.busy=self.fetching=True;self.notice.setText('Fetching complete runs; no claims, motion or execution sent.')
        def work():
            try:
                from .library import fetch_jobs
                self.import_results.put((fetch_jobs(endpoint,os.environ.get('PINCHY_JOB_TOKEN')),None))
            except Exception as e:self.import_results.put((None,str(e)))
        threading.Thread(target=work,daemon=True).start()

    def poll_import(self):
        try:jobs,error=self.import_results.get_nowait()
        except queue.Empty:return
        self.busy=self.fetching=False
        if error:self.notice.setText('HTTPS import failed: '+error);return
        if self.job['steps']:
            try:self.library.put(self.document())
            except Exception:pass
        for job in jobs:self.library.put(job)
        self.refresh_library();self.notice.setText(f'Imported {len(jobs)} complete runs. Select one and Plan; no motion sent.')

    def open_table_plane(self):
        from pinchy_motion.table_plane_panel import open_table_plane
        open_table_plane(self.node,self)

    @staticmethod
    def spin(value,low,high,suffix):
        box=QDoubleSpinBox();box.setRange(low,high);box.setDecimals(2);box.setValue(value);box.setSuffix(suffix);return box

    def invalidate(self,*args):
        if self.rendering:return
        had_plan=bool(self.plan_id)
        self.generation+=1;self.plan_id='';
        if self.library_active:self.library.state(self.library_active,'unplanned')
        self.minimum.setEnabled(self.range.isChecked() and not self.busy)
        if had_plan:self.notice.setText('Job or settings changed. Plan the complete job again before Execute.')

    def sync_poses(self):
        if self.selected<0 or 'point_set' not in self.job['steps'][self.selected]:return
        points=[]
        for row in range(self.poses.rowCount()):
            values=[float(self.poses.item(row,c).text()) for c in range(6)]
            points.append(dict(xyz=values[:3],rpy_deg=values[3:],contact=self.poses.item(row,6).checkState()==Qt.Checked))
        data=copy.deepcopy(self.job['steps'][self.selected]['point_set']);data['waypoints']=points
        self.job['steps'][self.selected]['point_set']=point_sets.normalize(data)

    def document(self):
        self.sync_poses();data=copy.deepcopy(self.job)
        data['settings']=dict(joint_speed_deg_s=self.speed.value(),joint_acceleration_deg_s2=self.acceleration.value(),tcp_min_speed_m_s=self.minimum.value()/1000 if self.range.isChecked() else 0.,tcp_speed_m_s=self.maximum.value()/1000,tcp_acceleration_m_s2=self.tcp_acceleration.value()/1000)
        return job_files.normalize(data)

    def pose_edited(self,*args):
        if not self.rendering:self.invalidate()

    def refresh_steps(self):
        self.rendering=True;self.steps.clear()
        for s in self.job['steps']:self.steps.addItem(s['name']+' — '+s['kind'])
        self.selected=-1;self.poses.setRowCount(0);self.rendering=False
        if self.job['steps']:self.steps.setCurrentRow(0)

    def select_step(self,row):
        if self.rendering:return
        try:self.sync_poses()
        except Exception as error:
            self.notice.setText(str(error));self.steps.blockSignals(True);self.steps.setCurrentRow(self.selected);self.steps.blockSignals(False);return
        self.selected=row;self.rendering=True;self.poses.setRowCount(0)
        self.drag_tilt.setValue(0.);self.drag_tilt.setEnabled(False)
        if row>=0:
            step=self.job['steps'][row];self.kind.setCurrentIndex(self.kind.findData(step['kind']))
            self.pressure_mode.setCurrentIndex(self.pressure_mode.findData(step.get('pressure','monitor')));self.pressure_mode.setEnabled(step['kind']=='stroke')
            if 'point_set' not in step:
                self.notes.setText(json.dumps(step,indent=2));self.rendering=False;return
            self.drag_tilt.setValue(step['point_set'].get('drag_tilt_deg',0.));self.drag_tilt.setEnabled(step['kind']=='stroke')
            self.poses.setRowCount(len(step['point_set']['waypoints']))
            for r,p in enumerate(step['point_set']['waypoints']):
                for c,v in enumerate([*p['xyz'],*p['rpy_deg']]):self.poses.setItem(r,c,QTableWidgetItem(f'{v:.9g}'))
                item=QTableWidgetItem();item.setFlags(Qt.ItemIsEnabled|Qt.ItemIsUserCheckable);item.setCheckState(Qt.Checked if p['contact'] else Qt.Unchecked);self.poses.setItem(r,6,item)
            self.notes.setText(step['point_set'].get('notes',''))
        self.rendering=False

    def pressure_changed(self,*args):
        if not self.rendering and self.selected>=0 and self.job['steps'][self.selected]['kind']=='stroke':
            self.job['steps'][self.selected]['pressure']=self.pressure_mode.currentData();self.invalidate()

    def tilt_changed(self,*args):
        if not self.rendering and self.selected>=0 and self.job['steps'][self.selected]['kind']=='stroke':
            self.job['steps'][self.selected]['point_set']['drag_tilt_deg']=self.drag_tilt.value();self.invalidate()

    def apply_job_settings(self):
        first=next((s['point_set'] for s in self.job['steps'] if 'point_set' in s),{})
        data=dict(first,**self.job.get('settings',{}));self.rendering=True
        for box,key,factor in [(self.speed,'joint_speed_deg_s',1),(self.acceleration,'joint_acceleration_deg_s2',1),(self.maximum,'tcp_speed_m_s',1000),(self.tcp_acceleration,'tcp_acceleration_m_s2',1000)]:
            if key in data:box.setValue(data[key]*factor)
        self.range.setChecked(data.get('tcp_min_speed_m_s',0.)>0)
        if data.get('tcp_min_speed_m_s',0.)>0:self.minimum.setValue(data['tcp_min_speed_m_s']*1000)
        self.rendering=False

    def kind_changed(self,*args):
        if not self.rendering and self.selected>=0 and 'point_set' in self.job['steps'][self.selected]:
            step=self.job['steps'][self.selected];step['kind']=self.kind.currentData()
            if step['kind']!='stroke':
                step['point_set']['drag_tilt_deg']=0.;self.drag_tilt.setValue(0.)
                step.pop('pressure',None);self.pressure_mode.blockSignals(True);self.pressure_mode.setCurrentIndex(0);self.pressure_mode.blockSignals(False)
            self.invalidate()

    def load_path(self,path):
        if self.busy:return
        try:
            data=job_files.read(path)
            if self.job['steps']:self.library.put(self.document())
            self.job=data;self.selected=-1;self.rendering=True
            first=next((s['point_set'] for s in data['steps'] if 'point_set' in s),dict(joint_speed_deg_s=60,joint_acceleration_deg_s2=180,tcp_speed_m_s=.018,tcp_acceleration_m_s2=.08,tcp_min_speed_m_s=.004))
            for box,key,factor in [(self.speed,'joint_speed_deg_s',1),(self.acceleration,'joint_acceleration_deg_s2',1),(self.maximum,'tcp_speed_m_s',1000),(self.tcp_acceleration,'tcp_acceleration_m_s2',1000)]:box.setValue(first[key]*factor)
            self.range.setChecked(first['tcp_min_speed_m_s']>0)
            if first['tcp_min_speed_m_s']>0:self.minimum.setValue(first['tcp_min_speed_m_s']*1000)
            self.rendering=False;self.library_active=self.library.put(data);self.refresh_library();self.refresh_steps();self.invalidate();self.notice.setText(f'Loaded {data["name"]}: {len(data["steps"])} steps. Plan checks the whole job; nothing moved.')
        except Exception as error:self.rendering=False;self.notice.setText(str(error))

    def load(self):
        path,_=QFileDialog.getOpenFileName(self,'Load local job','','JSON (*.json)')
        if path:self.load_path(path)

    def save(self):
        if self.busy:return
        path,_=QFileDialog.getSaveFileName(self,'Save local job','','JSON (*.json)')
        if path:
            try:job_files.write(path,self.document());self.notice.setText('Job saved. No motion sent.')
            except Exception as error:self.notice.setText(str(error))

    def add_file(self):
        if self.busy:return
        path,_=QFileDialog.getOpenFileName(self,'Add saved point-set step','','JSON (*.json)')
        if path:
            try:
                self.sync_poses();data=point_sets.read(path);self.job['steps'].append(dict(step_id=uuid.uuid4().hex[:12],name=data['name'],kind='pen_up' if data.get('source',{}).get('operation')=='lift' else 'stroke',point_set=data))
                self.refresh_steps();self.steps.setCurrentRow(len(self.job['steps'])-1);self.invalidate()
            except Exception as error:self.notice.setText(str(error))

    def remove_step(self):
        if not self.busy and self.selected>=0:self.job['steps'].pop(self.selected);self.selected=-1;self.refresh_steps();self.invalidate()

    def move_step(self,direction):
        if self.busy or self.selected<0:return
        try:
            self.sync_poses();i=self.selected;j=i+direction
            if not 0<=j<len(self.job['steps']):return
            self.job['steps'][i],self.job['steps'][j]=self.job['steps'][j],self.job['steps'][i];self.selected=-1;self.refresh_steps();self.steps.setCurrentRow(j);self.invalidate()
        except Exception as error:self.notice.setText(str(error))

    def append_current(self):
        if self.busy or self.selected<0 or 'point_set' not in self.job['steps'][self.selected]:return
        pose=self.status.get('current_pose_xyz_rpy_deg')
        if not pose or time.monotonic()-self.status_at>1:return
        try:
            self.sync_poses();self.job['steps'][self.selected]['point_set']['waypoints'].append(dict(xyz=pose[:3],rpy_deg=pose[3:],contact=False))
            row=self.selected;self.selected=-1;self.select_step(row);self.invalidate()
        except Exception as error:self.notice.setText(str(error))

    def remove_point(self):
        if self.busy:return
        row=self.poses.currentRow()
        if row>=0:self.poses.removeRow(row);self.invalidate()

    def plan(self):
        if self.busy:return
        try:
            data=self.document()
            if not self.status.get('ready') or self.status.get('hardware')!=self.hardware or time.monotonic()-self.status_at>1:raise ValueError('Matching fresh planner/controller status required')
            self.invalidate();generation=self.generation;self.busy=True;self.progress.setRange(0,0);self.notice.setText('Planning every job step and connection; no motion sent.')
            if self.library_active:self.library.state(self.library_active,'planning');self.refresh_library()
            self.planner.call_async(PlanJob.Request(job_json=json.dumps(data))).add_done_callback(lambda f:self.planned(f,generation))
            self.inbox_controls.on_plan_started()
        except Exception as error:self.notice.setText(str(error))

    def planned(self,future,generation):
        if generation!=self.generation:return
        self.busy=False;self.progress.setRange(0,100)
        try:
            result=future.result();self.plan_id=result.plan_id if result.success and all(r.get('execution_qualified',True) for r in json.loads(getattr(result,'steps_report_json','[]') or '[]')) else '';self.notice.setText(result.message)
            if self.library_active:self.library.state(self.library_active,'preview' if result.success else 'rejected');self.refresh_library()
            self.inbox_controls.on_planned(result.success,result.message)
        except Exception as error:self.notice.setText(str(error));self.inbox_controls.on_planned(False,str(error))

    def execute(self):
        if self.busy or self.grabber_status.get('grab_pending',False) or not self.plan_id or (self.hardware and not self.physical.isChecked()):return
        token=self.plan_id;self.plan_id='';self.busy=self.executing=True;
        if self.library_active:self.library.state(self.library_active,'executing');self.refresh_library()
        self.progress.setRange(0,100)
        try:
            future=self.execution.send_goal_async(ExecutePlan.Goal(plan_id=token,hardware_confirmed=self.hardware),feedback_callback=lambda m:self.progress.setValue(int(m.feedback.progress*100)))
            future.add_done_callback(self.accepted)
        except Exception as error:self.busy=self.executing=False;self.notice.setText(str(error))

    def accepted(self,future):
        try:
            self.goal=future.result()
            if not self.goal.accepted:raise ValueError('Preview rejected/expired; Plan complete job again')
            self.inbox_controls.on_executing()
            self.goal.get_result_async().add_done_callback(self.finished)
        except Exception as error:self.busy=self.executing=False;self.notice.setText(str(error))

    def finished(self,future):
        self.busy=self.executing=False;self.goal=None;self.plan_id=''
        try:
            result=future.result();self.notice.setText(result.result.message)
            state='completed' if result.result.success else 'stopped' if result.status==5 else 'failed'
            self.status.setdefault('job',{})['state']=state
            if self.library_active:self.library.state(self.library_active,state);self.refresh_library()
            self.inbox_controls.on_finished(state,result.result.message)
            self.banner.setText(('REAL hardware' if self.hardware else 'MOCK')+' | '+self.job['name']+' | '+state)
            if result.result.success:self.progress.setValue(100)
        except Exception as error:self.notice.setText(str(error))

    def stop(self,recover=False):
        self.invalidate();client=self.recover if recover else self.stopper
        if not client.service_is_ready():self.notice.setText('Stop/recovery service unavailable; use the existing arm control Stop');return
        def done(f):
            try:self.notice.setText(f.result().message)
            except Exception as error:self.notice.setText(str(error))
            if not self.executing:self.busy=False
            self.progress.setRange(0,100)
        client.call_async(Trigger.Request()).add_done_callback(done)

    def command_grabber(self,command):
        if self.busy or self.status.get('active',False) or (self.hardware and not self.physical.isChecked()):return
        def done(f):
            try:self.notice.setText(f.result().message)
            except Exception as error:self.notice.setText(str(error))
        self.grabber.call_async(GrabberCommand.Request(command=command,hardware_confirmed=self.hardware)).add_done_callback(done)

    def show_bounds(self):
        dialog=QDialog(self);dialog.setWindowTitle('Shared calibrated joint bounds — read only');layout=QVBoxLayout(dialog)
        table=QTableWidget(0,4);table.setHorizontalHeaderLabels(['Joint','Minimum °','Current °','Maximum °'])
        for name,row in self.status.get('joint_limits_deg',{}).items():
            i=table.rowCount();table.insertRow(i)
            for c,v in enumerate([name,row['minimum'],row['current'],row['maximum']]):
                item=QTableWidgetItem(str(v) if c==0 or v is None else f'{v:.2f}');item.setFlags(Qt.ItemIsEnabled|Qt.ItemIsSelectable);table.setItem(i,c,item)
        table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch);layout.addWidget(table);dialog.resize(650,320);dialog.show()

    def on_status(self,message):self.status=json.loads(message.data);self.status_at=time.monotonic()

    def tick(self):
        self.executor.spin_once(timeout_sec=0)
        self.free_drive_controls.refresh()
        self.poll_import()
        self.inbox_controls.tick()
        self.job_selector.setEnabled(not self.busy);self.new_job_button.setEnabled(not self.busy);self.fetch_button.setEnabled(not self.busy)
        fresh=time.monotonic()-self.status_at<=1;ready=fresh and self.status.get('ready',False) and self.status.get('hardware')==self.hardware and self.free_drive_controls.pending is None
        job=self.status.get('job') or {};state=job.get('state','idle')
        self.banner.setText(('REAL hardware' if self.hardware else 'MOCK')+' | '+self.job['name']+' | '+state+(' | feedback stale' if not fresh else ''))
        pose=self.status.get('current_pose_xyz_rpy_deg');actual=self.status.get('current_tcp_speed_m_s');commanded=self.status.get('commanded_tcp_speed_m_s')
        speed=lambda v:f'{v*1000:.1f} mm/s' if isinstance(v,(int,float)) and math.isfinite(v) else 'unavailable'
        self.current.setText(('Current TCP: XYZ '+', '.join(f'{v:+.4f}' for v in pose[:3])+' m; RPY '+', '.join(f'{v:+.1f}' for v in pose[3:])+'°\n' if pose and fresh else 'Current TCP: unavailable\n')+
            'Speed (encoder/model): '+speed(actual if fresh else None)+'; commanded: '+speed(commanded if fresh else None))
        if self.busy and not self.executing:
            progress=self.status.get('planning_progress',{})
            if progress.get('active'):
                prefix=f"Planning step {progress['job_step']}/{progress.get('job_steps','?')}: {progress.get('job_step_name','')}\n" if progress.get('job_step') else ''
                self.notice.setText(prefix+progress_text(progress))
        if self.executing and job.get('state')=='executing':self.notice.setText(f"Executing step {job.get('step_index',0)+1}/{job.get('step_count',0)}: {job.get('step_name','')}")
        self.plan_button.setEnabled(ready and bool(self.job['steps']) and not self.busy)
        confirmed=not self.hardware or self.physical.isChecked();self.execute_button.setEnabled(ready and bool(self.plan_id) and not self.busy and confirmed and not self.grabber_status.get('grab_pending',False))
        for b in self.edit_buttons:b.setEnabled(not self.busy)
        for w in (self.steps,self.poses,self.kind,self.speed,self.acceleration,self.range,self.maximum,self.tcp_acceleration,self.examples):w.setEnabled(not self.busy)
        self.minimum.setEnabled(not self.busy and self.range.isChecked())
        self.kind.setEnabled(not self.busy and self.selected>=0 and 'point_set' in self.job['steps'][self.selected])
        self.pressure_mode.setEnabled(not self.busy and self.selected>=0 and self.job['steps'][self.selected]['kind']=='stroke')
        self.drag_tilt.setEnabled(not self.busy and self.selected>=0 and self.job['steps'][self.selected]['kind']=='stroke')
        if not self.busy:
            if self.status.get('joint_limits_available',self.status.get('current_pose_xyz_rpy_deg') is not None):
                apply_cap(self.speed,self.status.get('max_speed_deg_s',math.degrees(MAX_SPEED)));apply_cap(self.acceleration,self.status.get('max_acceleration_deg_s2',math.degrees(MAX_ACCELERATION)))
        force=self.status.get('force_sensor',{})
        from pinchy_force.feedback import status_text
        self.force_info.setText(status_text(force))
        control=self.status.get('force_control',{})
        if control.get('active') or control.get('error'):self.force_info.setText(self.force_info.text().replace('automatic correction inactive','automatic: '+str(control.get('phase'))+' | '+str(control.get('error') or '')))
        grip=self.grabber_status
        text=('Grabber unavailable' if not self.grabber.service_is_ready() else
            'Grabber: closing; PWM will turn off automatically' if grip.get('grab_pending') else
            'Grabber: grip command complete; PWM off' if grip.get('state')=='grab_pwm_off' else
            'Grabber: PWM on' if grip.get('pwm_enabled') else 'Grabber: PWM off')
        self.grabber_info.setText(text)
        for button,key in [(self.grab_button,'grab_configured'),(self.release_button,'release_configured')]:button.setEnabled(not self.busy and not self.status.get('active',False) and confirmed and self.grabber.service_is_ready() and self.grabber_status.get(key,False) and not (key=='grab_configured' and self.grabber_status.get('grab_pending',False)))

    def closeEvent(self,event):
        if self.fetching:self.busy=self.fetching=False;self.timer.stop();event.accept();return
        if self.busy:self.stop();event.ignore()
        else:self.timer.stop();event.accept()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);app=QApplication(sys.argv[:1]);node=rclpy.create_node('pinchy_job_panel');window=JobPanel(node);window.show()
    def stop(signum,frame):
        if window.fetching:window.busy=window.fetching=False;app.quit();return
        if window.busy:
            window.stop()
            def wait():
                if window.busy:QTimer.singleShot(50,wait)
                else:app.quit()
            wait()
        else:app.quit()
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    try:return app.exec_()
    finally:
        window.timer.stop();window.executor.shutdown();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
