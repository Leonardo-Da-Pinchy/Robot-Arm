"""Corner check: the pen barely touches the saved face near each corner and reports how far
from the modelled face it found it.

For each corner of the mounted object's flat face (moved INSET_M in from both edges, so the
nib cannot slip off the corner) the arm:

1. moves to HOVER_M off the face along its normal (a planned move, from the caller),
2. moves straight in at APPROACH_M_S to START_M off the modelled face,
3. creeps at SEARCH_M_S until the pen sensor drops TOUCH_DROP_V below its free-air
   reading (the drawing touch threshold), at most SEARCH_PAST_M past the modelled face,
4. holds there at once, records the pen tip, and backs straight out to the hover point.

The sensor is watched during steps 2 and 3, so a face nearer than modelled is found during
the approach. A stale or invalid sensor, a reading below ABORT_DROP_V or Stop holds the arm
where it is. Moves are FollowJointTrajectory goals on the arm controller, as fine_teach
nudges and the touch-off arrows (no second servo writer).

The touch is detected about 0.1-0.2 mm after first contact (sensor filter, servo lag), so the
reported distance is that much past the true surface. A normal touch only measures the face
along its normal; it cannot check the corner's in-plane position.
"""
import math,threading,time
from collections import deque
import numpy as np

from pinchy_bringup.control_contract import JOINTS
from .force_control import TOUCH_DROP_V,STUCK_WARNING_V
from .geometry import forward_kinematics

INSET_M=.005          # probe this far in from each edge of the face
HOVER_M=.025          # planned move to here off the face
START_M=.008          # straight approach to here off the modelled face...
SEARCH_PAST_M=.008    # ...then creep, at most this far past it
APPROACH_M_S=.004
SEARCH_M_S=.001
RETREAT_M_S=.004
ABORT_DROP_V=.6       # pressing far harder than a touch: hold and stop
SENSOR_STALE_S=.15
HITS=2                # consecutive raw samples past the touch threshold
OK_MM=1.5             # every corner within this of the model: calibration looks right


def probe_points(corners,u,v,inset=INSET_M):
    """Corners moved `inset` in from both edges of the face (toward its centre)."""
    corners=np.asarray(corners,float);centre=corners.mean(0);u=np.asarray(u,float);v=np.asarray(v,float)
    return np.array([c-np.sign((c-centre)@u)*inset*u-np.sign((c-centre)@v)*inset*v for c in corners])


def timed_goal(start,path,piece_s):
    """Rest-to-rest FollowJointTrajectory goal from `start` through joint waypoints `path`, `piece_s` apart."""
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    points=[np.asarray(start,float)]+[np.asarray(q,float) for q in path];times=[k*piece_s for k in range(len(points))]
    goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=list(JOINTS)
    for k,(q,t) in enumerate(zip(points,times)):
        v=np.zeros(6) if k in (0,len(points)-1) else (points[k+1]-points[k-1])/(times[k+1]-times[k-1])
        p=JointTrajectoryPoint(positions=[float(x) for x in q],velocities=[float(x) for x in v],accelerations=[0.]*6)
        p.time_from_start.sec,p.time_from_start.nanosec=divmod(round(t*1e9),1_000_000_000);goal.trajectory.points.append(p)
    return goal


def summary(results,ok_mm=OK_MM):
    """(text, ok, mean offset m) for a list of per-corner results ({'name','offset_m' or 'error'})."""
    found=[r['offset_m'] for r in results if r.get('offset_m') is not None]
    if not found:return 'No corner was touched.',False,None
    mean=float(np.mean(found));worst=max(abs(x) for x in found)
    ok=len(found)==len(results) and worst*1000<=ok_mm
    text=(f"Face found {', '.join(f'{x*1000:+.1f}' for x in found)} mm from the model along its normal (+ = in front of the model, nearer the pen); "
          f"average {mean*1000:+.1f} mm, worst {worst*1000:.1f} mm. "+('Calibration looks right.' if ok else f'More than {ok_mm:g} mm off somewhere: re-centre on the average or redo the touch-off.' if len(found)==len(results) else 'Not every corner was found.'))
    return text,ok,mean


class ForceWatch:
    """Latest pen-sensor samples straight from the force node (50 Hz)."""
    def __init__(self,node):
        from pinchy_motion_interfaces.msg import ForceSample
        self.lock=threading.Lock();self.rows=deque(maxlen=200);self.count=0
        node.create_subscription(ForceSample,'/pinchy_force/sample',self.on_sample,10)
    def on_sample(self,m):
        with self.lock:self.rows.append((time.monotonic(),bool(m.valid),float(m.voltage),float(m.raw_voltage)));self.count+=1
    def latest(self):
        """(sample number, age s, valid, filtered V, raw V) or None."""
        with self.lock:
            if not self.rows:return None
            at,valid,v,raw=self.rows[-1];return self.count,time.monotonic()-at,valid,v,raw
    def settled(self,seconds=.4):
        """Mean filtered reading over the last `seconds`; raises unless fresh and valid throughout."""
        time.sleep(seconds)
        with self.lock:rows=[r for r in self.rows if time.monotonic()-r[0]<=seconds]
        if len(rows)<max(3,int(seconds*25)) or not all(r[1] for r in rows) or time.monotonic()-rows[-1][0]>SENSOR_STALE_S:
            raise ValueError('The pen sensor is not reading (stale or invalid); nothing touched')
        return float(np.mean([r[2] for r in rows]))


class CornerCheck:
    """Runs in a worker thread; `stop` (threading.Event) holds the arm and ends the check."""
    def __init__(self,session,watch,stop=None,report=print):
        self.session=session;self.watch=watch;self.stop=stop or threading.Event();self.report=report
    def tip(self,q=None):
        if q is None:q,_=self.session.state()
        if q is None:raise ValueError('No controller command feedback')
        return forward_kinematics(self.session.root(),dict(zip(JOINTS,q)),'pointer_tip')[:3,3]
    def send(self,goal):
        sent=self.session.client.send_goal_async(goal);self.session.wait(sent,3.);handle=sent.result()
        if not handle.accepted:raise ValueError('The arm controller refused the move')
        self.session.handle=handle;return handle
    def hold(self):
        """Stop where the arm is commanded now (replaces the moving goal)."""
        q,_=self.session.state();handle=self.send(timed_goal(q,[q],.15));done=handle.get_result_async();self.session.wait(done,3.);self.session.handle=None
        return q
    def line(self,offset,speed,piece,free=None):
        """Straight tip move by `offset` (m). With `free` (V), stop at a touch: returns the commanded joints there, else None."""
        from action_msgs.msg import GoalStatus
        from pinchy_bringup.control_contract import model_limits
        from .face_touch_window import plan_steps
        from .ik import BoundedIK
        reason=self.session.blocked()
        if reason:raise ValueError('Not moved: '+reason)
        root=self.session.root();q,_=self.session.state();count=max(1,int(math.ceil(np.linalg.norm(offset)/piece)))
        path=plan_steps(BoundedIK(root,model_limits(root)),q,np.asarray(offset,float),np.linalg.norm(offset)/count)
        handle=self.send(timed_goal(q,path,np.linalg.norm(offset)/count/speed));result=handle.get_result_async()
        hits=0;seen=None
        while not result.done():
            if self.stop.is_set():self.hold();raise ValueError('Stopped')
            if free is not None:
                row=self.watch.latest()
                if row is None or row[1]>SENSOR_STALE_S or not row[2]:self.hold();raise ValueError('Pen sensor went stale or invalid: held the arm where it was')
                number,_,_,_,raw=row
                if number!=seen:
                    seen=number;drop=free-raw
                    if drop>=ABORT_DROP_V:self.hold();raise ValueError(f'Pen pressed {drop:.2f} V below free air: held the arm; back away with the arrows')
                    hits=hits+1 if drop>=TOUCH_DROP_V else 0
                    if hits>=HITS:return self.hold()
            time.sleep(.004)
        self.session.handle=None;outcome=result.result()
        if outcome.status!=GoalStatus.STATUS_SUCCEEDED or outcome.result.error_code!=0:raise ValueError('Move did not finish cleanly: '+(outcome.result.error_string or f'status {outcome.status}'))
        return None
    def corner(self,point,normal,name,nominal_v=None):
        """Barely touch near one corner from the hover point; back out to it. Returns a result dict."""
        point=np.asarray(point,float);normal=np.asarray(normal,float)/np.linalg.norm(normal)
        free=self.watch.settled()
        if nominal_v and nominal_v-free>STUCK_WARNING_V:
            raise ValueError(f'The pen reads {free:.2f} V in the air ({nominal_v-free:.2f} V below free air): the spring block looks stuck pressed. Push and release it, then check again')
        q=self.line(point+normal*START_M-self.tip(),APPROACH_M_S,.001,free);early=q is not None
        if q is None:q=self.line(point-normal*SEARCH_PAST_M-self.tip(),SEARCH_M_S,.0005,free)
        result=dict(name=name,point_m=point.tolist(),free_v=free)
        if q is None:result.update(offset_m=None,error=f'No touch down to {SEARCH_PAST_M*1000:.0f} mm past the modelled face')
        else:
            contact=self.tip(q);result.update(offset_m=float((contact-point)@normal),contact_m=contact.tolist(),early=early)
        self.line(point+normal*HOVER_M-self.tip(),RETREAT_M_S,.002)
        return result
    def run(self,points,normal,names,go_to,nominal_v=None):
        """All corners: `go_to(hover_point)` makes the planned move to each hover point."""
        results=[]
        for point,name in zip(points,names):
            if self.stop.is_set():break
            go_to(np.asarray(point)+np.asarray(normal)/np.linalg.norm(normal)*HOVER_M);time.sleep(.3)
            r=self.corner(point,normal,name,nominal_v);results.append(r)
            self.report(r)
        return results


def recentre(setup,normal,shift_m):
    """Platform pose moved `shift_m` along the face normal (+ = toward the pen): (top_center_m, yaw_deg)."""
    centre=np.asarray(setup['platform']['top_center_m'],float)+np.asarray(normal,float)/np.linalg.norm(normal)*shift_m
    return centre.tolist(),float(setup['platform']['yaw_deg'])
