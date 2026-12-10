"""Draw window: pick a website drawing (or a built-in example) and draw all of it.

    ros2 run pinchy_jobs draw_runner        (robot terminal: `draw`)

Lists every drawing in ~/pinchy_inbox with its state, plus example drawings for
the mounted object, shows the platform object the drawing needs, and runs the
whole drawing: each part is planned by the shared motion server
(/pinchy_motion/plan_job) and, once its plan is accepted, executed
(/pinchy_motion/execute_plan), then the next part, until done.

Pen mode: "Touch and pressure" plans every stroke a few millimetres off the face
with automatic pressure along the face normal (seek, touch, hold 1 s, draw with
real-time correction, lift). "Air" traces 5 mm above the face without touching.

It adds no planner, controller or servo writer: it is a client of the same
services as the job window. No pen pickup or gripper steps are generated; the
pen must already be held. Website state events are written through the inbox
state machine; a drawing that already finished, and every example, is drawn as a
local run that reports nothing to the website.

Nothing here waits on a reply: every service call is asynchronous, and a run
whose motion server stops publishing status for 5 s is ended with a message.
"""
import copy,hashlib,json,math,re,sys,time
from pathlib import Path

OPEN_STATES=('awaiting_operator','plan_failed','stopped')
STATE_TEXT=dict(received='Received (not converted)',converted='Converted',awaiting_operator='Waiting to draw',planning='Planning',plan_failed='Plan failed',
    executing='Drawing',stopped='Stopped part-way',completed='Drawn',skipped='Skipped',cancelled='Cancelled on website',failed='Gave up',rejected='Rejected',
    example='Example (local)')
EXAMPLE_PREFIX='example_'
PEN_MODES=(('pressure','Touch and pressure: touch, press into the spring, hold; pushes deeper when the load lightens',.003),
           ('fixed','Fixed on the calibrated face: no pressure sensing, pen runs a set depth past the calibrated face (sensor only as overload stop)',.003),
           ('touch','Touch once, then hold that depth (only lost contact / overload corrected)',.003),
           ('air','Air: trace 5 mm above the face, no touching',.005))
STALE_S=5.
FOLLOW_MOVE_M=.002      # update the scene when the tracked platform moved this far...
FOLLOW_YAW_DEG=1.5      # ...or turned this much,
FOLLOW_STEADY_M=.003    # and only while tracking is steady (frame-to-frame spread)
FOLLOW_STEADY_DEG=3.
LIFT_M=.02


def example_jobs(setup):
    """Drawing jobs (website format) for simple shapes on each enabled face of the mounted object."""
    from pinchy_motion.drawing_surfaces import PATCHES
    from pinchy_motion.platform_setup import SHAPES,shape_points
    from pinchy_web_bridge.validate import stats
    jobs={}
    for patch_id in setup['enabled_patches']:
        patch=PATCHES[patch_id]
        if patch['object']!=setup['mounted']['object']:continue
        for shape in SHAPES:
            points=[[round(u,3),round(v,3)] for u,v in shape_points(patch_id,shape)]
            clean=[points[0]]+[p for a,p in zip(points,points[1:]) if math.dist(a,p)>=.25]
            strokes=[clean];measured=stats(strokes)
            job=dict(format='pinchy.drawing_job',version=1,job_id=f'{EXAMPLE_PREFIX}{patch_id}.{shape}',title=f'Example {shape} on the {patch["object_name"]} {patch["face_name"].lower()}',
                target=dict(object=patch['object'],face=patch['face'],patch_id=patch_id,catalog_version='local'),extent_mm=list(patch['extent_mm']),strokes=strokes,
                stats=dict(measured,draw_length_mm=round(measured['draw_length_mm'],3),travel_length_mm=round(measured['travel_length_mm'],3)))
            job['content_sha256']=hashlib.sha256(json.dumps(strokes).encode()).hexdigest()
            jobs[job['job_id']]=job
    return jobs


def job_rows(inbox,examples=None):
    """One row per stored drawing, newest first, then the examples. Unreadable folders are listed with their error."""
    rows=[]
    for job_id in inbox.received_jobs():
        try:
            job=inbox.job(job_id);state=inbox.state(job_id);summary=inbox.conversion(job_id) or {}
            rows.append(dict(job_id=job_id,title=job.get('title') or 'Untitled',object=job['target']['object'],patch_id=job['target']['patch_id'],
                strokes=job['stats']['stroke_count'],length_mm=job['stats']['draw_length_mm'],state=state,received=inbox.ack(job_id).get('at',''),
                parts=summary.get('parts'),done=len(inbox.parts_done(job_id)),cancel_requested=inbox.cancel_requested(job_id),error=summary.get('error','')))
        except Exception as error:
            rows.append(dict(job_id=job_id,title='(unreadable)',object='',patch_id='',strokes=0,length_mm=0.,state='rejected',received='',parts=None,done=0,cancel_requested=False,error=str(error)))
    rows.sort(key=lambda r:r['received'],reverse=True)
    for job_id,job in (examples or {}).items():
        rows.append(dict(job_id=job_id,title=job['title'],object=job['target']['object'],patch_id=job['target']['patch_id'],strokes=job['stats']['stroke_count'],
            length_mm=job['stats']['draw_length_mm'],state='example',received='',parts=None,done=0,cancel_requested=False,error=''))
    return rows


def with_pen_mode(setup,mode):
    """The setup with the window's pen mode; the saved setup file is not changed."""
    from pinchy_motion.drawing_surfaces import normalize_setup
    stand_off=dict((m,s) for m,_,s in PEN_MODES)[mode]
    result=copy.deepcopy(setup);result['drawing']=dict(result['drawing'],mode='pressure' if mode in ('touch','fixed') else mode,stand_off_m=stand_off)
    return normalize_setup(result)


# Default "Press" per pen mode (mm). pressure/touch: past the first touch, into the pen's spring block
# (~5 mm travel; the load hardly changes once 1-2 mm in). fixed: past the calibrated face.
PRESS_DEFAULT_MM=dict(pressure=0.,touch=0.,fixed=2.5)   # owner, Dec 9: no extra push after touch (3.1-3.3 V band)


def prepare(inbox,job_id,setup,job=None,drag_tilt_deg=0.,pressure_hold='band',press_m=None,start_stroke=1):
    """Convert the drawing with the current platform/object snapshot. Returns (parts, first part number, reportable)."""
    from pinchy_motion.drawing_jobs import convert
    local=job is not None
    job=job if local else inbox.job(job_id)
    if job['target']['object']!=setup['mounted']['object']:raise ValueError(f"This drawing is for the {job['target']['object']}; the saved setup has the {setup['mounted']['object']}")
    if job['target']['patch_id'] not in setup['enabled_patches']:raise ValueError(f"Face {job['target']['patch_id']} is not enabled in the drawing setup")
    if drag_tilt_deg and setup['drawing']['mode']!='pressure':raise ValueError('Drag tilt is for touch-and-pressure drawing')
    result=convert(job,setup,drag_tilt_deg,pressure_hold,press_m,start_stroke);parts=result['parts']
    # A resumed run (start_stroke > 1) is a different set of parts: run it locally so the website's
    # part bookkeeping for the full drawing is not mixed up with it.
    reportable=not local and start_stroke==1 and inbox.state(job_id) in OPEN_STATES
    first=1
    if reportable:
        done=inbox.parts_done(job_id)
        if done and (inbox.conversion(job_id) or {}).get('parts')!=len(parts):raise ValueError('Part count changed after some parts were drawn; give up this drawing and submit it again')
        if not done:inbox.write_conversion(job_id,parts,result['summary'])
        first=next((n for n in range(1,len(parts)+1) if n not in done),None)
        if first is None:raise ValueError('Every part of this drawing is already drawn')
    return parts,first,reportable


class Reporter:
    """Writes website job events for one run; silent for a local run."""
    def __init__(self,inbox,job_id,parts,enabled):self.inbox=inbox;self.job_id=job_id;self.parts=parts;self.enabled=enabled;self.error=''
    def event(self,state,detail,part,**fields):
        if not self.enabled:return
        try:
            if state=='planning' and self.inbox.state(self.job_id) in ('plan_failed','stopped'):
                self.inbox.append(self.job_id,'awaiting_operator','Operator continues',part=part,parts=self.parts)
            self.inbox.append(self.job_id,state,detail,part=part,parts=self.parts,**fields)
        except (OSError,ValueError) as error:self.error=str(error)


def lift_target(pose_xyz_rpy_deg,distance=LIFT_M):
    """Pose `distance` back along the pen axis from the current tip, same pen direction."""
    import numpy as np
    from scipy.spatial.transform import Rotation
    rotation=Rotation.from_euler('xyz',pose_xyz_rpy_deg[3:],degrees=True)
    axis=rotation.as_matrix()[:,2]   # pointer_tip z points out of the nib, into the surface
    return np.asarray(pose_xyz_rpy_deg[:3],dtype=float)-axis*distance,rotation.as_quat()


def follow_update(setup,samples):
    """Camera pose to move the scene object to, or None: (xyz, yaw_deg, why) when it really moved."""
    from pinchy_motion.platform_setup import average_pose
    if setup is None or len(samples)<5:return None
    from pinchy_motion.face_touch_off import corrected,locked
    if locked():return None   # pen calibration without a camera reference: never replace it
    try:xyz,yaw,spread,yaw_spread=average_pose(samples)
    except ValueError:return None
    xyz,yaw,_=corrected(xyz,yaw)   # keep a pen touch-off calibration
    if spread>FOLLOW_STEADY_M or yaw_spread>FOLLOW_STEADY_DEG:return None
    saved=setup['platform'];moved=math.dist(xyz,saved['top_center_m']);turned=abs((yaw-saved['yaw_deg']+180.)%360.-180.)
    if moved<FOLLOW_MOVE_M and turned<FOLLOW_YAW_DEG:return None
    return xyz,yaw,f'moved {moved*1000:.1f} mm, turned {turned:.1f}°'


def reach_hint(message,setup):
    """For reach failures, say where the scene has the platform: a wrong placement is the usual cause."""
    if not setup or not any(k in message for k in ('start IK','IK search','No complete stroke','No continuous IK','unreachable')):return ''
    (x,y,_),yaw=setup['platform']['top_center_m'],setup['platform']['yaw_deg']
    return (f' The scene has the platform at x {x*1000:.0f}, y {y*1000:.0f} mm, turned {yaw:.0f}° (design: x 279, y 0 mm, 0°, slope facing the arm).'
            ' If that is not where it really is, capture the placement again; a far or turned platform can put the face out of reach.')


def rviz_running():
    import subprocess
    try:return subprocess.run(['pgrep','-x','rviz2'],capture_output=True,timeout=2).returncode==0
    except Exception:return False


def start_rviz(model_xml,logger):
    """Open the shared planning RViz view: the stack's own layout and model parameters.

    RViz only displays the shared scene/trajectory; it gets no scene-publisher or controller
    settings (same rule as planning_stack.py), so it is not a second world source.
    """
    import importlib.util,tempfile,yaml
    from ament_index_python.packages import get_package_prefix
    path=Path(get_package_prefix('pinchy_moveit_config'))/'lib/pinchy_moveit_config/planning_stack.py'
    spec=importlib.util.spec_from_file_location('pinchy_planning_stack_view',path);stack=importlib.util.module_from_spec(spec);spec.loader.exec_module(stack)
    folder=Path(tempfile.mkdtemp(prefix='pinchy-draw-rviz-'))
    (folder/'planning.rviz').write_text(yaml.safe_dump(stack.visualization_config(False),sort_keys=False))
    values=stack.parameters(model_xml)
    (folder/'rviz-parameters.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':{k:v for k,v in values.items() if k.startswith('robot_description')}}}))
    return stack.RvizProcess(['ros2','run','rviz2','rviz2','-d',str(folder/'planning.rviz'),'--ros-args','--params-file',str(folder/'rviz-parameters.yaml')],logger)


def main():
    import signal
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from geometry_msgs.msg import PoseStamped
    from python_qt_binding.QtCore import QTimer,QPointF,QRectF,Qt
    from python_qt_binding.QtGui import QBrush,QColor,QPainter,QPen
    from python_qt_binding.QtWidgets import (QApplication,QWidget,QHBoxLayout,QVBoxLayout,QLabel,QPushButton,QCheckBox,QTableWidget,QTableWidgetItem,
        QHeaderView,QAbstractItemView,QProgressBar,QComboBox,QSpinBox,QDoubleSpinBox,QDialog)
    from pinchy_motion_interfaces.srv import PlanJob,PlanPose
    from pinchy_motion_interfaces.action import ExecutePlan
    from pinchy_motion.platform_box import PlatformBox
    from pinchy_motion.planning_progress import progress_text
    from pinchy_web_bridge.inbox import Inbox

    COLOURS=dict(completed='#208040',awaiting_operator='#1a4fa0',plan_failed='#b00020',stopped='#b06000',failed='#808080',skipped='#808080',cancelled='#808080',rejected='#808080',example='#6a3fa0')

    class DrawingPicture(QDialog):
        """The drawing on its face: outline, strokes in drawing order, green start dots."""
        def __init__(self,parent,job):
            super().__init__(parent);self.job=job;self.setWindowTitle('Drawing: '+(job.get('title') or job.get('job_id','')));self.resize(540,640)
        def paintEvent(self,event):
            from pinchy_motion.drawing_jobs import order_strokes
            painter=QPainter(self);painter.setRenderHint(QPainter.Antialiasing);painter.fillRect(self.rect(),QColor('white'))
            width,height=self.job['extent_mm'];margin=30.;scale=min((self.width()-2*margin)/width,(self.height()-2*margin-60)/height)
            cx,cy=self.width()/2,(self.height()-60)/2
            def at(u,v):return QPointF(cx+u*scale,cy-v*scale)  # u right, v up
            painter.setPen(QPen(QColor('#999999'),1.5,Qt.DashLine));painter.drawRect(QRectF(at(-width/2,height/2),at(width/2,-height/2)))
            strokes=self.job['strokes']
            try:order=order_strokes(strokes)
            except Exception:order=list(range(len(strokes)))
            for number,index in enumerate(order,1):
                stroke=strokes[index];painter.setPen(QPen(QColor('#1a3fa0'),2.))
                for a,b in zip(stroke,stroke[1:]):painter.drawLine(at(*a),at(*b))
                painter.setPen(QPen(QColor('#208040'),1.));painter.setBrush(QBrush(QColor('#208040')));painter.drawEllipse(at(*stroke[0]),3.5,3.5)
                if len(order)<=40:painter.setPen(QColor('#208040'));painter.drawText(at(*stroke[0])+QPointF(5,-5),str(number))
                painter.setBrush(Qt.NoBrush)
            painter.setPen(QColor('#333333'))
            painter.drawText(QRectF(10,self.height()-66,self.width()-20,62),int(Qt.TextWordWrap),
                f"{self.job['target']['patch_id']}  {width:.0f}×{height:.0f} mm, {len(strokes)} strokes. Up in the picture = up the face. Green dots = stroke starts, numbered in drawing order.")

    class DrawRunner(QWidget):
        def __init__(self,node,inbox=None):
            super().__init__();self.node=node;self.inbox=inbox or Inbox(create=True);self.setWindowTitle('Pinchy drawings')
            self.executor=SingleThreadedExecutor(context=node.context);self.executor.add_node(node)
            self.model=None;self.rviz=None;self.want_rviz=True;self.shown_object=None
            self.status={};self.status_at=0.;self.rows=[];self.run=None;self.goal=None;self.refreshed=0.;self.examples={};self.examples_for=None
            outer=QHBoxLayout(self);left=QVBoxLayout();outer.addLayout(left,3)
            self.banner=QLabel('Waiting for the robot');left.addWidget(self.banner)
            left.addWidget(QLabel('Drawings in the inbox (newest first), then examples for the mounted object. Pick one, then draw it.'))
            self.table=QTableWidget(0,7);self.table.setHorizontalHeaderLabels(['Drawing','Object / face','Strokes','Length','State','Received','Picture'])
            self.table.setSelectionBehavior(QAbstractItemView.SelectRows);self.table.setSelectionMode(QAbstractItemView.SingleSelection);self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
            self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents);self.table.horizontalHeader().setSectionResizeMode(0,QHeaderView.Stretch)
            self.table.itemSelectionChanged.connect(self.selected);left.addWidget(self.table,1)
            self.detail=QLabel('No drawing selected.');self.detail.setWordWrap(True);left.addWidget(self.detail)
            row=QHBoxLayout();row.addWidget(QLabel('Pen:'));self.pen=QComboBox()
            for mode,text,_ in PEN_MODES:self.pen.addItem(text,mode)
            row.addWidget(self.pen,1);row.addWidget(QLabel('Drag tilt:'));self.tilt=QSpinBox();self.tilt.setRange(0,15);self.tilt.setSuffix('°')
            self.tilt.setToolTip('Pen leans back against the stroke direction (touch and pressure only). Pressure still pushes along the face normal.')
            row.addWidget(self.tilt)
            row.addWidget(QLabel('Press:'));self.press=QDoubleSpinBox();self.press.setRange(0.,4.);self.press.setSingleStep(.5);self.press.setDecimals(1);self.press.setSuffix(' mm')
            self.press.setToolTip('Touch and pressure / touch: how far to press past the first touch, into the pen\'s spring (about 5 mm of travel; '
                                  'the load hardly changes once 1-2 mm in). Fixed: how far the tip runs past the calibrated face. Resets to the mode default when the mode changes.')
            self.pen.currentIndexChanged.connect(lambda _:self.press.setValue(PRESS_DEFAULT_MM.get(self.pen.currentData(),0.)))
            self.press.setValue(PRESS_DEFAULT_MM.get(self.pen.currentData(),0.))
            row.addWidget(self.press)
            row.addWidget(QLabel('Start at stroke:'));self.start_at=QSpinBox();self.start_at.setRange(1,999);self.start_at.setValue(1)
            self.start_at.setToolTip('1 = the whole drawing. N = continue from stroke N (the number shown as “Stroke N” while drawing): that stroke and every later one, in the same order. Filled in automatically when a drawing stops. A resumed run reports nothing to the website.')
            row.addWidget(self.start_at);self.start_job=None;left.addLayout(row)
            self.follow=QCheckBox('Follow the camera: the object on the holder tracks the real platform (frozen while planning and drawing)')
            self.follow.setChecked(True);left.addWidget(self.follow);self.following_at=0.;self.follow_busy=False
            self.physical=QCheckBox('Confirm physical execution: the arm will move, pen already held, platform clear');left.addWidget(self.physical)
            row=QHBoxLayout();self.preview_button=QPushButton('Plan first part only (preview)');self.preview_button.clicked.connect(lambda:self.start(False))
            self.draw_button=QPushButton('Plan and draw whole drawing');self.draw_button.clicked.connect(lambda:self.start(True))
            self.stop_button=QPushButton('Stop / hold');self.stop_button.clicked.connect(self.stop)
            self.lift_button=QPushButton(f'Lift pen clear ({LIFT_M*1000:.0f} mm back)');self.lift_button.clicked.connect(self.lift)
            self.skip_button=QPushButton('Give up on this drawing');self.skip_button.clicked.connect(self.give_up)
            self.rviz_button=QPushButton('Open RViz');self.rviz_button.clicked.connect(self.open_rviz)
            for b in (self.preview_button,self.draw_button,self.stop_button,self.lift_button,self.skip_button,self.rviz_button):row.addWidget(b)
            left.addLayout(row);self.progress=QProgressBar();self.progress.setRange(0,100);left.addWidget(self.progress)
            self.notice=QLabel('');self.notice.setWordWrap(True);left.addWidget(self.notice)
            right=QVBoxLayout();outer.addLayout(right,1)
            self.platform=PlatformBox(node,lambda data,path:None,compact=True);right.addWidget(self.platform,1)
            self.touch_button=QPushButton('Calibrate the face with the pen (touch the corners)');self.touch_button.setMinimumHeight(36)
            self.touch_button.setToolTip('Move the pen with arrow buttons to touch the face corners; each one shows in RViz; then fit and save the platform position')
            self.touch_button.clicked.connect(self.open_touch_off);right.addWidget(self.touch_button);self.touch_window=None
            self.calibration=QLabel('');self.calibration.setWordWrap(True);right.addWidget(self.calibration);self.calibration_at=0.
            self.offset_box=QCheckBox('Add the pen offset to the camera placement (untick: camera placement as-is; the calibration is kept)')
            self.offset_box.setToolTip('The face pen calibration is kept as an offset from where the camera sees the platform, in the platform frame, so it follows the platform and applies to any object on it')
            self.offset_box.toggled.connect(self.toggle_offset);right.addWidget(self.offset_box)
            self.link_button=QPushButton('Link the camera to this calibration (only if the platform has not moved since the touch-off)')
            self.link_button.clicked.connect(self.link_camera);right.addWidget(self.link_button)
            qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(String,'/pinchy_motion/status',self.on_status,qos)
            node.create_subscription(String,'/robot_description',lambda m:setattr(self,'model',m.data),qos)
            self.planner=node.create_client(PlanJob,'/pinchy_motion/plan_job');self.pose_planner=node.create_client(PlanPose,'/pinchy_motion/plan_pose')
            self.execution=ActionClient(node,ExecutePlan,'/pinchy_motion/execute_plan');self.stopper=node.create_client(Trigger,'/pinchy_motion/stop')
            self.timer=QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(50);self.resize(1350,680);self.refresh()
        # State ---------------------------------------------------------------
        def on_status(self,message):
            try:self.status=json.loads(message.data);self.status_at=time.monotonic()
            except ValueError:pass
        def hardware(self):return bool(self.status.get('hardware'))
        def fresh(self):return time.monotonic()-self.status_at<1.5
        def ready(self):return self.fresh() and bool(self.status.get('ready'))
        def current(self):
            row=self.table.currentRow();return self.rows[row] if 0<=row<len(self.rows) else None
        def setup(self):return with_pen_mode(self.platform.setup,self.pen.currentData())
        def update_examples(self):
            key=json.dumps([self.platform.setup.get('mounted'),self.platform.setup.get('enabled_patches')],sort_keys=True)
            if key!=self.examples_for:
                try:self.examples=example_jobs(self.platform.setup)
                except Exception as error:self.examples={};self.notice.setText('Examples unavailable: '+str(error))
                self.examples_for=key
        def refresh(self):
            self.update_examples()
            rows=job_rows(self.inbox,self.examples);keep=(self.current() or {}).get('job_id')
            if [(r['job_id'],r['state'],r['done']) for r in rows]!=[(r['job_id'],r['state'],r['done']) for r in self.rows]:
                self.rows=rows;self.table.blockSignals(True);self.table.setRowCount(len(rows))
                for i,r in enumerate(rows):
                    state=STATE_TEXT.get(r['state'],r['state'])+(f" ({r['done']}/{r['parts']} parts)" if r['parts'] and r['parts']>1 else '')
                    for column,text in enumerate([r['title'],r['patch_id'],str(r['strokes']),f"{r['length_mm']:.0f} mm",state,r['received'][:19].replace('T',' ')]):
                        item=QTableWidgetItem(text)
                        if column==4 and r['state'] in COLOURS:item.setForeground(QBrush(QColor(COLOURS[r['state']])))
                        self.table.setItem(i,column,item)
                    view=QPushButton('View');view.clicked.connect(lambda checked=False,job_id=r['job_id']:self.show_picture(job_id));self.table.setCellWidget(i,6,view)
                index=next((i for i,r in enumerate(rows) if r['job_id']==keep),-1)
                if index>=0:self.table.selectRow(index)
                self.table.blockSignals(False)
            self.describe()
        def describe(self):
            r=self.current()
            if not r:self.detail.setText('No drawing selected.');return
            if r['state']=='example':how='Example drawing: a local run that reports nothing to the website.'
            elif r['state'] in OPEN_STATES:how='Will report progress to the website.'
            else:how='Already '+STATE_TEXT.get(r['state'],r['state']).lower()+': drawing it again is a local re-run and reports nothing to the website.'
            text=f"“{r['title']}” needs the {r['object']} on the platform, face {r['patch_id']}. {how}"
            if r['cancel_requested']:text+=' The website asked to cancel this drawing.'
            if r['error']:text+=' Problem: '+r['error']
            self.detail.setText(text)
        def selected(self):
            r=self.current()
            if r and r['job_id']!=self.start_job and not self.run:self.start_job=r['job_id'];self.start_at.setValue(1)
            if r and r['object'] and not self.run:
                try:
                    self.platform.select_object(r['object'])
                    if r['object']!=self.shown_object and self.fresh():self.show_object(r['object'])
                except ValueError as error:self.notice.setText(str(error))
            self.describe()
        def show_object(self,name):
            """Put the selected drawing's object on the holder in the shared scene (and RViz) now."""
            self.shown_object=name;self.notice.setText(f'Showing the {name} on the holder…')
            def done(ok,message):
                if not ok:self.shown_object=None
                if not self.run:self.notice.setText((f'The {name} is on the holder in RViz.' if ok else f'Could not show the {name}: '+message))
            try:self.platform.save(on_done=done)
            except Exception as error:done(False,str(error))
        def follow_tick(self):
            """While idle, move the scene object to where the camera sees the platform."""
            if not self.follow.isChecked() or self.run or self.follow_busy or not self.ready() or time.monotonic()-self.following_at<2.:return
            r=self.current();name=(r or {}).get('object') or (self.platform.setup or {}).get('mounted',{}).get('object')
            update=follow_update(self.platform.setup,self.platform.fresh())
            if not update or not name:return
            xyz,yaw,why=update;self.following_at=time.monotonic();self.follow_busy=True
            self.platform.captured=(xyz,yaw,f"Camera tracking {time.strftime('%Y-%m-%d %H:%M:%S')} (draw window follow; {why})")
            def done(ok,message):
                self.follow_busy=False
                if not self.run:self.notice.setText(f'Platform {why}: scene updated.' if ok else 'Could not follow the platform: '+message)
            try:self.platform.select_object(name);self.shown_object=name;self.platform.save(on_done=done)
            except Exception as error:done(False,str(error))
        def toggle_offset(self,on):
            """Add or leave out the pen offset, then re-place the object from the camera (or the touched placement)."""
            from pinchy_motion import face_touch_off as touch
            from pinchy_motion.platform_setup import average_pose
            self.calibration_at=0.
            if self.run is not None:self.notice.setText('Finish or stop the drawing first.');self.sync_offset_box();return
            if not touch.set_enabled(on):self.notice.setText('No face pen calibration is saved yet.');self.sync_offset_box();return
            data=touch.active();name=(self.platform.setup or {}).get('mounted',{}).get('object')
            if on and data and not data.get('camera'):
                xyz,yaw,how=data['touched']['top_center_m'],data['touched']['yaw_deg'],'touched placement restored (no camera reference)'
            else:
                try:xyz,yaw,_,_=average_pose(self.platform.fresh())
                except ValueError:
                    self.notice.setText('Pen offset '+('on' if on else 'off')+'. The camera does not see the platform now: the object moves when it does (Follow the camera or Capture current placement).');return
                xyz,yaw,_=touch.corrected(xyz,yaw);how='camera placement'+(' + pen offset' if on else ' as-is')
            self.platform.captured=(xyz,yaw,f"{how[0].upper()+how[1:]} {time.strftime('%Y-%m-%d %H:%M:%S')} (draw window)")
            def done(ok,message):self.notice.setText(('Pen offset '+('ON' if on else 'OFF')+f': {how}; scene updated.') if ok else 'Could not move the object: '+message)
            try:
                if name:self.platform.select_object(name)
                self.platform.save(on_done=done)
            except Exception as error:done(False,str(error))
        def sync_offset_box(self):
            from pinchy_motion import face_touch_off as touch
            self.offset_box.blockSignals(True);self.offset_box.setChecked(touch.active() is not None);self.offset_box.blockSignals(False)
        def link_camera(self):
            from python_qt_binding.QtWidgets import QMessageBox
            from pinchy_motion import face_touch_off as touch
            from pinchy_motion.platform_setup import average_pose
            try:xyz,yaw,spread,_=average_pose(self.platform.fresh())
            except ValueError as error:self.notice.setText('The camera must see the platform steadily: '+str(error));return
            if QMessageBox.question(self,'Link the camera',f'Use the camera\'s current view of the platform (x {xyz[0]*1000:.0f}, y {xyz[1]*1000:.0f} mm, yaw {yaw:.1f}°) as the reference for the pen calibration? '
                'Only right if the platform has not moved since the touch-off (Check corners in the face window first).')!=QMessageBox.Yes:return
            try:data=touch.link_camera(xyz,yaw)
            except ValueError as error:self.notice.setText(str(error));return
            self.calibration_at=0.
            self.notice.setText(f"Camera linked: the pen offset is {math.hypot(*data['offset_in_platform_frame_m'])*1000:.1f} mm, {data['yaw_offset_deg']:+.2f}° from the camera's placement and now follows the platform.")
        def open_touch_off(self):
            if self.run is not None:self.notice.setText('Finish or stop the drawing first.');return
            if self.touch_window is not None and self.touch_window.isVisible():self.touch_window.raise_();return
            self.follow.setChecked(False)   # the object must not move while its corners are being touched
            try:
                from pinchy_motion.face_touch_window import make_window
                self.touch_window=make_window(self.node,self);self.touch_window.show()
                self.notice.setText('Face calibration open. “Follow the camera” is paused; turn it back on after saving if you want.')
                if not rviz_running():self.open_rviz()
            except Exception as error:self.notice.setText('Could not open the face calibration: '+str(error))
        def open_rviz(self):
            self.want_rviz=True;self.rviz_tick(force=True)
        def rviz_tick(self,force=False):
            if self.rviz is not None:
                try:self.rviz.check()
                except Exception:pass
                if self.rviz.process.poll() is not None:self.rviz=None
            if not self.want_rviz or self.rviz is not None:return
            if rviz_running() and not force:self.want_rviz=False;return  # the stack's RViz is already open
            if rviz_running():self.notice.setText('RViz is already open.');self.want_rviz=False;return
            if not self.model:
                if force:self.notice.setText('Waiting for the robot model to open RViz…')
                return
            self.want_rviz=False
            try:self.rviz=start_rviz(self.model,self.node.get_logger());self.notice.setText('Opened RViz (shared planning view).')
            except Exception as error:self.notice.setText('Could not open RViz: '+str(error))
        def show_picture(self,job_id):
            try:
                job=self.examples[job_id] if job_id in self.examples else self.inbox.job(job_id)
                dialog=DrawingPicture(self,job);dialog.show();self.pictures=[d for d in getattr(self,'pictures',[]) if d.isVisible()]+[dialog]
            except Exception as error:self.notice.setText('No picture: '+str(error))
        def job_for(self,r):return self.examples.get(r['job_id']) if r['state']=='example' else None
        # Running -------------------------------------------------------------
        def start(self,execute):
            r=self.current()
            if self.run or not r:return
            if not self.ready():self.notice.setText('Robot not ready: '+str(self.status.get('reason') or 'no fresh status from the motion server'));return
            if execute and self.hardware() and not self.physical.isChecked():self.notice.setText('Tick “Confirm physical execution” first.');return
            if r['state']=='example' and r['job_id'] not in self.examples:self.notice.setText('That example no longer matches the mounted object; pick another.');return
            self.shown_object=r['object'];self.run=dict(job_id=r['job_id'],title=r['title'],execute=execute,stage='showing object',job=self.job_for(r),since=time.monotonic(),mode=self.pen.currentData(),tilt=self.tilt.value() if self.pen.currentData() in ('pressure','touch','fixed') else 0,
                press=self.press.value()/1000. if self.pen.currentData() in PRESS_DEFAULT_MM else None,start=self.start_at.value())
            self.notice.setText(f"Showing the {r['object']} at the saved platform position…")
            try:
                update=follow_update(self.platform.setup,self.platform.fresh()) if self.follow.isChecked() else None
                if update:self.platform.captured=(update[0],update[1],f"Camera tracking {time.strftime('%Y-%m-%d %H:%M:%S')} (at run start; {update[2]})")
                self.platform.select_object(r['object']);self.platform.save(on_done=self.object_shown)
            except Exception as error:self.fail(str(error))
        def object_shown(self,ok,message):
            if not self.run or self.run.get('stage')!='showing object':return
            if not ok:self.fail('Could not show the object in the scene: '+message);return
            try:
                parts,first,reportable=prepare(self.inbox,self.run['job_id'],with_pen_mode(self.platform.setup,self.run['mode']),self.run['job'],self.run['tilt'],self.run['mode'] if self.run['mode'] in ('touch','fixed') else 'band',self.run.get('press'),self.run.get('start',1))
                self.run.update(parts=parts,part=first,reporter=Reporter(self.inbox,self.run['job_id'],len(parts),reportable and self.run['execute']))
                self.plan_part()
            except Exception as error:self.fail(str(error))
        def plan_part(self):
            run=self.run;n,total=run['part'],len(run['parts']);run['stage']='planning';run['since']=time.monotonic();self.progress.setRange(0,0)
            self.notice.setText(f'Planning part {n} of {total}; no motion sent.');run['reporter'].event('planning',f'Planning part {n} of {total}',n)
            if not self.planner.service_is_ready():self.fail('Motion planning server unavailable',plan_failed=True);return
            future=self.planner.call_async(PlanJob.Request(job_json=json.dumps(run['parts'][n-1])))
            token=run['token']=object();future.add_done_callback(lambda f,t=token:self.planned(f,t))
        def current_run(self,token):
            return self.run if self.run is not None and self.run.get('token') is token else None
        def planned(self,future,token=None):
            run=self.run if token is None else self.current_run(token)
            if not run or run.get('stage')!='planning':return
            self.progress.setRange(0,100)
            try:
                result=future.result();qualified=all(s.get('execution_qualified',True) for s in json.loads(getattr(result,'steps_report_json','[]') or '[]'))
                if not result.success:self.fail('Plan failed: '+result.message+reach_hint(result.message,self.platform.setup),plan_failed=True);return
                if not run['execute']:self.notice.setText(f"Preview ready for part {run['part']} of {len(run['parts'])}: {result.message} Nothing moved.");self.run=None;return
                if not qualified:self.fail('Plan is preview-only (not qualified for execution): '+result.message,plan_failed=True);return
                n,total=run['part'],len(run['parts']);run['stage']='executing';run['since']=time.monotonic();self.notice.setText(f'Drawing part {n} of {total}…')
                self.execution.send_goal_async(ExecutePlan.Goal(plan_id=result.plan_id,hardware_confirmed=self.hardware()),
                    feedback_callback=self.feedback).add_done_callback(lambda f,t=run.get('token'):self.accepted(f,t))
            except Exception as error:self.fail(str(error),plan_failed=True)
        def feedback(self,message):
            try:
                self.progress.setValue(int(message.feedback.progress*100))
                if self.run and message.feedback.stage:
                    self.run['phase']=message.feedback.stage;m=re.match(r'Stroke (\d+)',message.feedback.stage)
                    if m:self.run['last_stroke']=int(m.group(1))
            except Exception:pass
        def accepted(self,future,token=None):
            run=self.run if token is None else self.current_run(token)
            if not run:return
            try:
                self.goal=future.result()
                if not self.goal.accepted:self.fail('The robot refused the plan (expired or changed); draw again',plan_failed=True);return
                run['reporter'].event('executing',f"Drawing part {run['part']} of {len(run['parts'])}",run['part']);self.goal.get_result_async().add_done_callback(lambda f,t=token:self.finished(f,t))
            except Exception as error:self.fail(str(error),plan_failed=True)
        def finished(self,future,token=None):
            run=self.run if token is None else self.current_run(token);self.goal=None
            if not run:return
            try:
                result=future.result().result;n,total=run['part'],len(run['parts'])
                if not result.success:self.fail(f'Stopped in part {n} of {total}: '+result.message+' — if the pen is still on the object, press “Lift pen clear”.',stopped=True);return
                if n>=total:
                    run['reporter'].event('completed','All parts drawn',n,progress=1.);self.progress.setValue(100)
                    self.start_at.setValue(1)
                    self.notice.setText(f"*** DONE: “{run['title']}” drawn ({total} part{'s' if total>1 else ''}) at {time.strftime('%H:%M:%S')} ***"+self.report_note(run));self.run=None
                else:
                    run['reporter'].event('awaiting_operator',f'Part {n} of {total} done',n,progress=round(n/total,4));run['part']=n+1;self.plan_part()
            except Exception as error:self.fail(str(error),stopped=True)
            self.refreshed=0.
        def report_note(self,run):
            reporter=run.get('reporter');return (' (website state not recorded: '+reporter.error+')') if reporter and reporter.error else ''
        def fail(self,message,plan_failed=False,stopped=False):
            run=self.run;self.run=None;self.goal=None;self.progress.setRange(0,100)
            if run and run.get('reporter'):
                if plan_failed:run['reporter'].event('plan_failed',message,run['part'])
                elif stopped:run['reporter'].event('stopped',message,run['part'])
            resume=''
            if run and run.get('last_stroke') and run.get('execute') and stopped:
                self.start_at.setValue(run['last_stroke']);resume=f" To continue: lift the pen if needed, then press Draw: “Start at stroke” is set to {run['last_stroke']}, where it stopped."
            self.notice.setText('NOT DRAWN: '+message+(self.report_note(run) if run else '')+resume);self.refreshed=0.
        def stop(self):
            if self.stopper.service_is_ready():self.stopper.call_async(Trigger.Request())
            else:self.notice.setText('Stop service unavailable; use the main window Stop')
            if self.run and self.run.get('stage') in ('showing object','planning'):self.fail('Stopped by the operator before any motion of this part',plan_failed=self.run.get('stage')=='planning')
            elif self.run and self.run.get('stage')=='lifting':self.run=None;self.notice.setText('Lift stopped.')
        # Recovery: move the pen straight back along its own axis --------------
        def lift(self):
            if self.run:return
            pose=self.status.get('current_pose_xyz_rpy_deg')
            if not self.ready() or not pose:self.notice.setText('Robot not ready: '+str(self.status.get('reason') or 'no fresh status from the motion server'));return
            if self.hardware() and not self.physical.isChecked():self.notice.setText('Tick “Confirm physical execution” first.');return
            xyz,quat=lift_target(pose);target=PoseStamped();target.header.frame_id='base_link'
            target.pose.position.x,target.pose.position.y,target.pose.position.z=(float(v) for v in xyz)
            target.pose.orientation.x,target.pose.orientation.y,target.pose.orientation.z,target.pose.orientation.w=(float(v) for v in quat)
            self.run=dict(stage='lifting',since=time.monotonic(),title='lift',token=object())
            if not self.pose_planner.service_is_ready():self.fail('Pose planner unavailable');return
            # The object can make the start state invalid when the pen is pressed into it:
            # take the drawing objects out of the scene for the lift, then show them again.
            self.notice.setText('Lifting the pen: removing the drawing object from the scene for the lift…')
            token=self.run['token']
            def after_clear(ok,message):
                if self.current_run(token) is None:return
                request=PlanPose.Request(target=target,velocity_scaling=.2,acceleration_scaling=.2,orientation_mode='tool_axis',path_mode='cartesian')
                self.pose_planner.call_async(request).add_done_callback(lambda f:self.lift_planned(f,token))
            self.platform.remove(on_done=after_clear)
        def lift_planned(self,future,token):
            run=self.current_run(token)
            if not run:return
            try:
                result=future.result()
                if not result.success:self.restore_scene();self.fail('Lift not planned: '+result.message+'. Use free drive or the pose panel.');return
                self.execution.send_goal_async(ExecutePlan.Goal(plan_id=result.plan_id,hardware_confirmed=self.hardware())).add_done_callback(lambda f:self.lift_accepted(f,token))
            except Exception as error:self.restore_scene();self.fail(str(error))
        def lift_accepted(self,future,token):
            if not self.current_run(token):return
            try:
                goal=future.result()
                if not goal.accepted:self.restore_scene();self.fail('Lift refused by the robot');return
                goal.get_result_async().add_done_callback(lambda f:self.lift_done(f,token))
            except Exception as error:self.restore_scene();self.fail(str(error))
        def lift_done(self,future,token):
            if not self.current_run(token):return
            self.run=None
            try:ok=future.result().result.success;message=future.result().result.message
            except Exception as error:ok,message=False,str(error)
            self.restore_scene()
            self.notice.setText(('Pen lifted clear. ' if ok else 'Lift did not finish: '+message+' ')+'Showing the object again.')
        def restore_scene(self):
            try:self.platform.save()
            except Exception as error:self.notice.setText('Object not shown again: '+str(error))
        def give_up(self):
            r=self.current()
            if self.run or not r:return
            if r['state']=='example':self.notice.setText('Examples have nothing to give up.');return
            target='skipped' if r['state']=='awaiting_operator' else 'failed' if r['state'] in ('plan_failed','stopped') else None
            if target is None:self.notice.setText('Only a waiting, failed or stopped drawing can be given up.');return
            try:self.inbox.append(r['job_id'],target,'Skipped by the operator' if target=='skipped' else 'Operator gave up');self.notice.setText('Marked as '+target+'.')
            except (OSError,ValueError) as error:self.notice.setText(str(error))
            self.refreshed=0.
        def watchdog(self):
            """End a run whose motion server went quiet; late replies are then ignored."""
            run=self.run
            if not run:return
            if time.monotonic()-self.status_at>STALE_S and time.monotonic()-run['since']>STALE_S:
                was=run.get('stage');self.fail(f'No status from the motion server for {STALE_S:.0f} s while {was}; check the arm window and Stop/hold if it is moving',
                    plan_failed=was=='planning',stopped=was=='executing')
        def tick(self):
            try:self.executor.spin_once(timeout_sec=0)
            except Exception as error:self.notice.setText('ROS: '+str(error))
            ready=self.ready();self.watchdog()
            if time.monotonic()-self.calibration_at>2.:
                self.calibration_at=time.monotonic()
                try:
                    from pinchy_motion import face_touch_off as touch
                    self.calibration.setText(touch.describe());self.sync_offset_box();self.offset_box.setEnabled(touch.saved() is not None and self.run is None)
                    self.link_button.setVisible(touch.locked());self.link_button.setEnabled(touch.locked() and len(self.platform.fresh())>=5 and self.run is None)
                except Exception as error:self.calibration.setText('Face pen calibration: '+str(error))
            phase=(self.run or {}).get('phase')
            self.banner.setText(('Robot not connected' if not self.fresh() else ('REAL hardware' if self.hardware() else 'MOCK')+' | '+str(self.status.get('stage',''))+(' | '+str(self.status.get('reason')) if self.status.get('reason') else '')))
            self.physical.setVisible(self.hardware());idle=self.run is None;chosen=self.current() is not None
            confirmed=not self.hardware() or self.physical.isChecked()
            self.preview_button.setEnabled(ready and idle and chosen);self.draw_button.setEnabled(ready and idle and chosen and confirmed)
            self.lift_button.setEnabled(ready and idle and confirmed);self.skip_button.setEnabled(idle and chosen);self.table.setEnabled(idle);self.pen.setEnabled(idle);self.tilt.setEnabled(idle and self.pen.currentData() in ('pressure','touch','fixed'));self.press.setEnabled(idle and self.pen.currentData() in PRESS_DEFAULT_MM)
            progress=self.status.get('planning_progress') or {}
            if self.run and self.run.get('stage')=='planning' and progress.get('active'):self.notice.setText(f"Planning part {self.run['part']} of {len(self.run['parts'])}: "+progress_text(progress))
            elif self.run and self.run.get('stage')=='executing' and phase:
                force=self.status.get('force_control') or {};sensor=self.status.get('force_sensor') or {}
                extra=f" | push {force.get('normal_offset',0)*1000:+.1f} mm" if force.get('phase') else ''
                if sensor.get('filtered_voltage_v') is not None:extra+=f" | sensor {sensor['filtered_voltage_v']:.2f} V"
                self.notice.setText(f"Drawing part {self.run['part']} of {len(self.run['parts'])}: {phase}{extra}")
            if time.monotonic()-self.refreshed>1.:
                self.refreshed=time.monotonic();self.rviz_tick();self.follow_tick()
                r=self.current()
                if r and r['object'] and not self.run and self.shown_object is None and self.ready():self.show_object(r['object'])
                try:self.platform.refresh()
                except Exception as error:self.notice.setText('Platform: '+str(error))
                try:
                    if self.fresh():self.inbox.write_session('hardware' if self.hardware() else 'mock',self.run['job_id'] if self.run and self.run.get('reporter') and self.run['reporter'].enabled else None)
                    self.refresh()
                except Exception as error:self.notice.setText('Inbox: '+str(error))

    main.DrawRunner=DrawRunner
    if getattr(main,'build_only',False):return DrawRunner
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);app=QApplication(sys.argv[:1]);node=rclpy.create_node('pinchy_draw_runner');window=DrawRunner(node);window.show()
    signal.signal(signal.SIGINT,lambda *a:app.quit());signal.signal(signal.SIGTERM,lambda *a:app.quit())
    try:return app.exec_()
    finally:
        window.timer.stop()
        if window.rviz is not None:window.rviz.close()
        window.executor.shutdown();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


def window_class():
    main.build_only=True
    try:return main()
    finally:main.build_only=False


if __name__=='__main__':sys.exit(main())
