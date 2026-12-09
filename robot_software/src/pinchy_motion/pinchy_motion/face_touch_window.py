"""Pen touch-off of the mounted object's face, from a window with arrow buttons.

Moves go through the arm controller exactly like fine_teach nudges (no second servo writer):
each arrow press moves the pen tip in a straight line in the face's frame, split into 1 mm
pieces that keep the pen's direction (twist free), so ordinary steps are not refused. Touched
corners appear in RViz immediately (/pinchy_motion/touch_off_points) next to the modelled
corners; after three, the fitted face outline is shown. Saving moves the platform so the
model face passes through the touched corners and keeps the camera correction, as before.
"""
import json,math,queue,threading,time
import numpy as np

from pinchy_bringup.control_contract import JOINTS,model_limits
from . import face_touch_off as touch
from .geometry import forward_kinematics

TOPIC='/pinchy_motion/touch_off_points'
STEPS_MM=(.2,.5,1.,2.,5.,10.)
PIECE_M=.001
HOVER_M=.025
CONTACT_V=(.10,.6)      # touch at 0.10 V drop (owner, Dec 9), confirmed only if it holds 1 s (not a transient)
TOUCH_CONFIRM_S=1.


def plan_steps(solver,q,offset,piece=PIECE_M):
    """Joint waypoints that move the pen tip by `offset` (m, base frame) in a straight line.

    The pen direction is held and its twist left free; each 1 mm piece is seeded from the last,
    so the arm follows continuously. Falls back to letting the pen angle drift slightly
    (position only) where holding the direction has no solution."""
    q=np.asarray(q,float);start=solver.evaluate(q)[0];count=max(1,int(math.ceil(np.linalg.norm(offset)/piece)))
    out=[]
    for k in range(1,count+1):
        target=start.copy();target[:3,3]=start[:3,3]+np.asarray(offset)*k/count
        near=lambda c,q=q:np.max(np.abs(np.asarray(c)-q))<.5   # only rules out jumping to another arm branch
        found=solver.search(target,q,'tool_axis',valid=near,budget=.6)
        if found is None:found=solver.search(target,q,'position',valid=near,budget=.6)
        if found is None:raise ValueError(f'The arm cannot reach {np.linalg.norm(offset)*k/count*1000:.1f} mm in that direction from here (out of reach or at a joint limit)')
        q=np.asarray(found,float);out.append(q.copy())
    return out


def markers(frame_id,modeled,touched,live=None,fitted=None,names=touch.CORNER_NAMES):
    from visualization_msgs.msg import Marker,MarkerArray
    from geometry_msgs.msg import Point
    array=MarkerArray();clear=Marker();clear.action=Marker.DELETEALL;array.markers.append(clear);ident=[0]
    def add(kind,ns,scale,color,points=(),pose=None,text=''):
        m=Marker();m.header.frame_id=frame_id;m.ns=ns;m.id=ident[0];ident[0]+=1;m.type=kind;m.action=Marker.ADD
        m.scale.x,m.scale.y,m.scale.z=(float(x) for x in scale);m.color.r,m.color.g,m.color.b,m.color.a=(float(x) for x in color);m.pose.orientation.w=1.;m.text=text
        if pose is not None:m.pose.position.x,m.pose.position.y,m.pose.position.z=(float(v) for v in pose)
        for p in points:m.points.append(Point(x=float(p[0]),y=float(p[1]),z=float(p[2])))
        array.markers.append(m)
    loop=lambda pts:list(pts)+[pts[0]]
    add(Marker.LINE_STRIP,'modeled face',(.0015,0,0),(.6,.6,.6,.9),loop(modeled))
    for i,p in enumerate(modeled):
        add(Marker.SPHERE,'modeled corners',(.006,.006,.006),(.6,.6,.6,.9),pose=p)
        add(Marker.TEXT_VIEW_FACING,'modeled labels',(0,0,.012),(.8,.8,.8,1.),pose=np.asarray(p)+[0,0,.012],text=names[i]+' (model)')
    for i,p in touched.items():
        add(Marker.SPHERE,'touched corners',(.008,.008,.008),(.1,.9,.2,1.),pose=p)
        add(Marker.LINE_LIST,'touch error',(.001,0,0),(1.,.3,.2,1.),[modeled[i],p])
        add(Marker.TEXT_VIEW_FACING,'touched labels',(0,0,.012),(.2,1.,.3,1.),pose=np.asarray(p)+[0,0,-.012],
            text=f'{names[i]} touched ({np.linalg.norm(np.subtract(p,modeled[i]))*1000:.1f} mm from model)')
    if fitted is not None:add(Marker.LINE_STRIP,'fitted face',(.003,0,0),(1.,.55,0.,1.),loop(fitted))
    if live is not None:add(Marker.SPHERE,'pen tip now',(.005,.005,.005),(1.,1.,0.,1.),pose=live)
    return array


def make_window(parent_node,parent=None):
    """Build the touch-off window (Qt imported lazily so tests can import this module)."""
    from python_qt_binding.QtCore import QTimer,Qt
    from python_qt_binding.QtWidgets import QDialog,QVBoxLayout,QHBoxLayout,QGridLayout,QLabel,QPushButton,QComboBox,QCheckBox,QMessageBox
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from rclpy.action import ActionClient
    from geometry_msgs.msg import PoseStamped
    from scipy.spatial.transform import Rotation
    from std_srvs.srv import Trigger
    from visualization_msgs.msg import MarkerArray
    from pinchy_motion_interfaces.srv import PlanPose
    from pinchy_motion_interfaces.action import ExecutePlan
    from . import platform_setup as ps
    from .drawing_surfaces import PATCHES,default_setup_path,read_setup
    from .fine_teach import Session
    from .ik import BoundedIK

    class Window(QDialog):
        def __init__(self):
            super().__init__(parent);self.setWindowTitle('Calibrate the face with the pen')
            self.setup=read_setup(default_setup_path());name=self.setup['mounted']['object']
            faces=[p for p in self.setup['enabled_patches'] if PATCHES[p]['object']==name and PATCHES[p]['surface']['kind']=='plane']
            if not faces:raise ValueError(f'The {name} has no flat enabled face to touch off')
            self.patch=faces[0];uv=touch.corner_uv(self.patch);self.modeled=touch.modeled_corners(self.setup,self.patch,uv)
            _,u,v,_=touch.face_frame(self.patch);R=touch.object_pose(self.setup)[:3,:3];self.u,self.v=R@u,R@v;self.n=np.cross(self.u,self.v)
            self.touched={};self.fitted=None;self.result=None;self.free_v=None;self.touch_since=None;self.busy=False;self.events=queue.Queue();self.camera=[]
            self.node=rclpy.create_node('pinchy_face_touch_window',context=parent_node.context)
            self.session=Session(self.node)
            qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.marker_pub=self.node.create_publisher(MarkerArray,TOPIC,qos)
            self.planner=self.node.create_client(PlanPose,'/pinchy_motion/plan_pose');self.executor_client=ActionClient(self.node,ExecutePlan,'/pinchy_motion/execute_plan')
            self.applier=self.node.create_client(Trigger,'/pinchy_motion/apply_drawing_setup')
            self.node.create_subscription(PoseStamped,'/pinchy_perception/platform_pose_base',self.on_camera,10)
            self.executor=MultiThreadedExecutor(context=parent_node.context);self.executor.add_node(self.node)
            self.spinner=threading.Thread(target=self.executor.spin,daemon=True);self.spinner.start()
            layout=QVBoxLayout(self)
            info=QLabel(f"<b>{PATCHES[self.patch]['object_name']} – {PATCHES[self.patch]['face_name']}</b>. "
                "For each corner: <b>Go near next corner</b> (or use the arrows), then move the pen tip until it <b>just touches the very corner</b> "
                "(sensor shows <i>touching</i>), then <b>Add this corner</b>. The points appear in RViz (display “Pen touch-off points”). "
                "Three corners are enough; four is best. Then <b>Fit and save</b>.");info.setWordWrap(True);layout.addWidget(info)
            self.confirm=QCheckBox('The arm will move: pen held as for drawing, area clear, hand near Stop');layout.addWidget(self.confirm)
            row=QHBoxLayout();row.addWidget(QLabel('Step:'));self.step=QComboBox()
            for mm in STEPS_MM:self.step.addItem(f'{mm:g} mm',mm)
            self.step.setCurrentIndex(3);row.addWidget(self.step);row.addStretch(1);layout.addLayout(row)
            grid=QGridLayout();layout.addLayout(grid)
            def button(text,direction,r,c):
                b=QPushButton(text);b.setMinimumHeight(40);b.clicked.connect(lambda:self.jog(direction));grid.addWidget(b,r,c)
            button('▲  Up the face',lambda:self.v,0,1);button('◀  Left',lambda:-self.u,1,0);button('Right  ▶',lambda:self.u,1,2);button('▼  Down the face',lambda:-self.v,2,1)
            button('Toward the face (press in)',lambda:-self.n,0,3);button('Away from the face',lambda:self.n,2,3)
            button('World up (+z)',lambda:np.array([0.,0.,1.]),0,4);button('World down (−z)',lambda:np.array([0.,0.,-1.]),2,4)
            self.status=QLabel('…');self.status.setWordWrap(True);layout.addWidget(self.status)
            self.sensor=QLabel('Pen sensor: …');layout.addWidget(self.sensor)
            row=QHBoxLayout();self.go_button=QPushButton('Go near next corner');self.go_button.clicked.connect(self.go_near)
            self.add_button=QPushButton('Add this corner');self.add_button.clicked.connect(self.add)
            self.undo_button=QPushButton('Undo last corner');self.undo_button.clicked.connect(self.undo)
            self.save_button=QPushButton('Fit and save');self.save_button.clicked.connect(self.save)
            self.stop_button=QPushButton('Stop');self.stop_button.clicked.connect(self.stop)
            for b in (self.go_button,self.add_button,self.undo_button,self.save_button,self.stop_button):row.addWidget(b)
            layout.addLayout(row);self.corners=QLabel('');self.corners.setWordWrap(True);layout.addWidget(self.corners);self.message=QLabel('');self.message.setWordWrap(True);layout.addWidget(self.message)
            self.timer=QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(150);self.resize(860,420);self.show_corners();self.publish()
        # ROS side ---------------------------------------------------------------------------
        def on_camera(self,m):
            if m.header.frame_id!='base_link':return
            t=np.eye(4);q=m.pose.orientation;t[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();t[:3,3]=[m.pose.position.x,m.pose.position.y,m.pose.position.z]
            self.camera=[(at,x) for at,x in self.camera if time.monotonic()-at<3.]+[(time.monotonic(),t)]
        def hardware(self):
            with self.session.lock:return bool(self.session.status.get('hardware'))
        def tip(self):
            commanded,_=self.session.state()
            if commanded is None:return None
            return forward_kinematics(self.session.root(),dict(zip(JOINTS,commanded)),'pointer_tip')[:3,3]
        def drop(self):
            with self.session.lock:data=dict(self.session.status.get('force_sensor') or {})
            v=data.get('filtered_voltage_v')
            if not data.get('valid') or not isinstance(v,(int,float)):return None
            self.free_v=v if self.free_v is None else max(self.free_v,v)
            return self.free_v-v
        def publish(self,live=None):
            try:self.marker_pub.publish(markers('base_link',self.modeled,self.touched,live,self.fitted))
            except Exception:pass
        # Moves (run in a worker thread; the Qt timer reports) ---------------------------------
        def background(self,label,work):
            if self.busy:self.message.setText('Still moving; wait for it to finish (or press Stop).');return
            if not self.confirm.isChecked() and self.hardware():self.message.setText('Tick the “arm will move” box first.');return
            reason=self.session.blocked()
            if reason:self.message.setText('Not moved: '+reason);return
            self.busy=True;self.message.setText(label+'…')
            def run():
                try:self.events.put(('done',work() or 'Done.'))
                except Exception as error:self.events.put(('error',str(error)))
            threading.Thread(target=run,daemon=True).start()
        def jog(self,direction):
            mm=self.step.currentData();d=np.asarray(direction(),float);d=d/np.linalg.norm(d)
            def work():
                root=self.session.root();commanded,_=self.session.state();solver=BoundedIK(root,model_limits(root))
                for q in plan_steps(solver,commanded,d*mm/1000):self.session.step_to(list(q))
                return f'Moved {mm:g} mm.'
            self.background(f'Moving {mm:g} mm',work)
        def go_near(self):
            i=next((k for k in range(4) if k not in self.touched),None)
            if i is None:self.message.setText('All four corners are added; Fit and save.');return
            def work():
                if not self.planner.service_is_ready() or not self.executor_client.server_is_ready():raise ValueError('Motion server planning is not available')
                z=-self.n;x=np.cross([0.,1.,0.],z);x/=np.linalg.norm(x);R=np.column_stack([x,np.cross(z,x),z])
                point=self.modeled[i]+self.n*HOVER_M;target=PoseStamped();target.header.frame_id='base_link'
                target.pose.position.x,target.pose.position.y,target.pose.position.z=(float(c) for c in point)
                qx,qy,qz,qw=Rotation.from_matrix(R).as_quat();target.pose.orientation.x,target.pose.orientation.y,target.pose.orientation.z,target.pose.orientation.w=float(qx),float(qy),float(qz),float(qw)
                message=''
                for mode in ('tool_axis','position'):
                    future=self.planner.call_async(PlanPose.Request(target=target,velocity_scaling=.25,acceleration_scaling=.25,orientation_mode=mode,path_mode=''))
                    self.session.wait(future,60.);result=future.result()
                    if result.success:break
                    message=result.message
                else:raise ValueError('Could not plan a move near that corner: '+message+'. Use the arrows instead.')
                sent=self.executor_client.send_goal_async(ExecutePlan.Goal(plan_id=result.plan_id,hardware_confirmed=self.hardware()));self.session.wait(sent,5.)
                handle=sent.result()
                if not handle.accepted:raise ValueError('The robot refused the move')
                done=handle.get_result_async();self.session.wait(done,90.)
                if not done.result().result.success:raise ValueError('Move did not finish: '+done.result().result.message)
                time.sleep(.4);self.free_v=None
                return f'About {HOVER_M*1000:.0f} mm off the modelled {touch.CORNER_NAMES[i].upper()} corner. Press “Toward the face” until the sensor says touching, line up on the corner, then Add.'
            self.background(f'Moving near the {touch.CORNER_NAMES[i]} corner',work)
        def stop(self):
            self.session.cancel()
            client=self.node.create_client(Trigger,'/pinchy_motion/stop')
            if client.service_is_ready():client.call_async(Trigger.Request())
            self.message.setText('Stop sent.')
        # Corners ---------------------------------------------------------------------------
        def add(self):
            i=next((k for k in range(4) if k not in self.touched),None)
            if i is None:self.message.setText('All four corners are added; Fit and save (or Undo).');return
            if self.busy:self.message.setText('Wait for the move to finish.');return
            sample=None
            for _ in range(10):
                try:sample=self.session.capture();break
                except ValueError as error:last=str(error);time.sleep(.2)
            if sample is None:self.message.setText(last);return
            tip=forward_kinematics(self.session.root(),dict(zip(JOINTS,sample['joint_radians'])),'pointer_tip')[:3,3]
            d=self.drop();confirmed=self.touch_confirmed()   # read before anything resets the free-air reference
            self.touched[i]=tip
            self.refit();self.show_corners();self.publish(tip)
            self.message.setText(f'{touch.CORNER_NAMES[i].upper()} added (shown green in RViz).'+('' if d is None or confirmed else
                f' Note: the pen sensor did not show a steady touch (drop {d:.2f} V; touch is {CONTACT_V[0]:.2f} V held 1 s); redo it (Undo) if the tip was not touching.'))
        def undo(self):
            if self.touched:i=max(self.touched);self.touched.pop(i);self.refit();self.show_corners();self.publish();self.message.setText(f'{touch.CORNER_NAMES[i]} removed.')
        def refit(self):
            self.fitted=self.result=None
            if len(self.touched)<3:return
            idx=sorted(self.touched);self.fit_error=''
            try:self.result=touch.fit_platform(self.setup,self.modeled[idx],np.array([self.touched[i] for i in idx]),self.modeled)+(idx,)
            except ValueError as error:self.fit_error=str(error);return
            self.fitted=np.asarray(self.result[3]['fitted_corners_m'])
        def show_corners(self):
            lines=[]
            for i,name in enumerate(touch.CORNER_NAMES):
                if i in self.touched:
                    d=self.touched[i]-self.modeled[i]
                    lines.append(f'<b>{name}</b>: touched, {np.linalg.norm(d)*1000:.1f} mm from the model (right {d@self.u*1000:+.1f}, up {d@self.v*1000:+.1f}, out of the face {d@self.n*1000:+.1f} mm)')
                else:lines.append(f'{name}: not yet')
            if self.result:
                centre,yaw,residuals,summary,_=self.result
                lines.append(f"<b>Fit:</b> platform moves x {summary['shift_m'][0]*1000:+.1f}, y {summary['shift_m'][1]*1000:+.1f}, z {summary['shift_m'][2]*1000:+.1f} mm, turns {summary['turn_deg']:+.2f}°, "
                             f"face kept at its modelled angle and centred on the touched corners (along the face normal they are "
                             +', '.join(f'{v*1000:+.1f}' for v in summary['normal_residuals_m'])+" mm from it); "
                             f"corners agree to {max(residuals)*1000:.1f} mm after the fit"+(' — <b>a corner looks wrong; redo it</b>' if max(residuals)>.003 else '')+'. Orange outline in RViz.')
            if not self.result and getattr(self,'fit_error',''):lines.append('<b>Cannot fit:</b> '+self.fit_error)
            self.corners.setText('<br>'.join(lines))
        def save(self):
            if not self.result:self.message.setText(getattr(self,'fit_error','') or 'Add at least three corners first.');return
            centre,yaw,residuals,summary,idx=self.result
            if QMessageBox.question(self,'Save platform',f"Move the platform to the touched position (x {summary['shift_m'][0]*1000:+.1f}, y {summary['shift_m'][1]*1000:+.1f}, z {summary['shift_m'][2]*1000:+.1f} mm, turn {summary['turn_deg']:+.2f}°) and save?")!=QMessageBox.Yes:return
            rms=math.sqrt(sum(r*r for r in residuals)/len(residuals));setup=read_setup(default_setup_path())
            new=ps.updated_setup(setup,setup['mounted']['object'],setup['mounted']['seating_yaw_deg'],centre,yaw,
                f"Pen touch-off of {self.patch} corners {time.strftime('%Y-%m-%d %H:%M:%S')} ({len(idx)} corners, rms {rms*1000:.1f} mm, normal {min(summary['normal_residuals_m'])*1000:+.1f}..{max(summary['normal_residuals_m'])*1000:+.1f} mm)",summary.get('tilt_deg'))
            ps.save_setup(new)
            fresh=[t for at,t in self.camera if time.monotonic()-at<2.]
            try:camera_xyz,camera_yaw,_,_=ps.average_pose(fresh)
            except ValueError:camera_xyz=camera_yaw=None
            touch.write_reference(camera_xyz,camera_yaw,centre,yaw,dict(patch_id=self.patch,corners=[touch.CORNER_NAMES[i] for i in idx],residuals_m=residuals,
                touched_m=[self.touched[i].tolist() for i in idx],modeled_m=[self.modeled[i].tolist() for i in idx],
                touched_in_object_frame_m=[(np.linalg.inv(touch.object_pose(new))@np.r_[self.touched[i],1.])[:3].tolist() for i in idx],**summary))
            if self.applier.service_is_ready():self.applier.call_async(Trigger.Request())
            self.setup=new;self.modeled=touch.modeled_corners(new,self.patch);self.refit();self.show_corners();self.publish()
            self.message.setText(f"SAVED: platform x {centre[0]*1000:.1f}, y {centre[1]*1000:.1f}, z {centre[2]*1000:.1f} mm, yaw {yaw:.2f}°. "
                +('Camera follow keeps this correction.' if camera_xyz is not None else 'The camera did not see the platform: turn OFF “Follow the camera” or it will move the object again.'))
        # UI refresh --------------------------------------------------------------------------
        def tick(self):
            while not self.events.empty():
                kind,text=self.events.get();self.busy=False;self.message.setText(('' if kind=='done' else 'Stopped: ')+text)
            try:
                tip=self.tip();reason=self.session.blocked()
                if tip is not None:
                    d=tip-self.modeled[next((k for k in range(4) if k not in self.touched),0)]
                    self.status.setText(('MOVING… ' if self.busy else '')+('' if not reason else 'Not ready: '+reason+'. ')+
                        f'Pen tip x {tip[0]*1000:.1f}, y {tip[1]*1000:.1f}, z {tip[2]*1000:.1f} mm; next modelled corner is '
                        f'right {d@self.u*1000:+.1f}, up {d@self.v*1000:+.1f}, out of the face {d@self.n*1000:+.1f} mm from the tip.')
                    self.publish(tip)
                else:self.status.setText('Waiting for the arm… '+reason)
            except ValueError as error:self.status.setText(str(error))
            d=self.drop();now=time.monotonic()
            if d is not None and d>=CONTACT_V[0]:self.touch_since=self.touch_since or now
            else:self.touch_since=None
            held=0. if self.touch_since is None else now-self.touch_since
            self.sensor.setText('Pen sensor: not reading' if d is None else f'Pen sensor drop {d:.2f} V: '+(
                '<b>pressing too hard</b> (move away a little)' if d>CONTACT_V[1] else
                '<b>touching (steady 1 s)</b>' if held>=TOUCH_CONFIRM_S else f'touch? confirming… {held:.1f} s' if self.touch_since else 'not touching'))
        def touch_confirmed(self):
            return self.touch_since is not None and time.monotonic()-self.touch_since>=TOUCH_CONFIRM_S
        def closeEvent(self,event):
            self.timer.stop()
            try:self.executor.shutdown(timeout_sec=1.)
            except Exception:pass
            try:self.node.destroy_node()
            except Exception:pass
            super().closeEvent(event)
    return Window()
