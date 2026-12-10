#!/usr/bin/env python3
"""Corner check and pen-offset switching: a simulated arm controller and pen sensor (no ROS graph).

The simulated controller follows FollowJointTrajectory goals in real time (a new goal replaces
the running one, as the arm controller does); the pen tip reaches the commanded joints 80 ms
late (servo lag) and the sensor reads the Dec 9 curve (3.41 V free, -0.46 V/mm for 1.5 mm, then
the spring plateau), filtered like the force node. Speeds are scaled up 4x (lag scaled down to
match) to keep the test short; the depth overshoot is then what it is at the real speeds.
"""
import copy,json,math,sys,tempfile,threading,time,unittest
import xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/pinchy_motion'))
from pinchy_bringup.control_contract import JOINTS,model_limits
from pinchy_motion import face_check as check
from pinchy_motion import face_touch_off as touch
from pinchy_motion.drawing_surfaces import read_setup
from pinchy_motion.geometry import forward_kinematics
from pinchy_motion.ik import BoundedIK
from scipy.spatial.transform import Rotation

FAST=4.
PATCH='plane_45_deg.slope'


def setup():
    s=read_setup(ROOT/'calibration/drawing_setup.json');s['platform'].pop('tilt_deg',None);return s


class Future:
    def __init__(self,value=None,done=False):self.value=value;self.event=threading.Event();(self.event.set() if done else None)
    def done(self):return self.event.is_set()
    def result(self):return self.value
    def finish(self,value):self.value=value;self.event.set()


class Arm:
    """Session stand-in: commanded joints follow the latest goal; `lagged` is where the tip really is."""
    def __init__(self,root,q):
        self.lock=threading.Lock();self._root=root;self.q=np.asarray(q,float);self.history=deque(maxlen=400);self.handle=None;self.generation=0;self.status={}
        self.client=self;self.goals=0
    def root(self):return self._root
    def state(self):
        with self.lock:return list(self.q),list(self.q)
    def blocked(self):return ''
    def wait(self,future,seconds):
        if not future.event.wait(seconds):raise ValueError('timeout')
    def cancel(self):pass
    def lagged(self,lag):
        now=time.monotonic()
        with self.lock:
            old=[q for t,q in self.history if t<=now-lag]
            return old[-1] if old else self.q.copy()
    def send_goal_async(self,goal):
        from action_msgs.msg import GoalStatus
        from control_msgs.action import FollowJointTrajectory
        points=[(p.time_from_start.sec+p.time_from_start.nanosec*1e-9,np.array(p.positions)) for p in goal.trajectory.points]
        with self.lock:self.generation+=1;mine=self.generation;self.goals+=1
        result=Future()
        def run():
            began=time.monotonic()
            while True:
                t=time.monotonic()-began
                with self.lock:
                    if self.generation!=mine:
                        r=FollowJointTrajectory.Result();r.error_code=0;result.finish(type('R',(),dict(status=GoalStatus.STATUS_ABORTED,result=r))());return
                    k=next((i for i,(tp,_) in enumerate(points) if tp>=t),None)
                    if k is None:self.q=points[-1][1].copy()
                    elif k==0:self.q=points[0][1].copy()
                    else:
                        (t0,q0),(t1,q1)=points[k-1],points[k];self.q=q0+(q1-q0)*(t-t0)/(t1-t0)
                    self.history.append((time.monotonic(),self.q.copy()))
                if k is None:
                    r=FollowJointTrajectory.Result();r.error_code=0;result.finish(type('R',(),dict(status=GoalStatus.STATUS_SUCCEEDED,result=r))());return
                time.sleep(.005)
        threading.Thread(target=run,daemon=True).start()
        handle=type('H',(),dict(accepted=True,get_result_async=lambda self:result,cancel_goal_async=lambda self:None))()
        return Future(handle,True)


class Pen:
    """ForceWatch stand-in: the true face sits `nearer_m` in front of the modelled one."""
    def __init__(self,arm,point,normal,nearer_m,stuck_v=0.,lag=.08/FAST):
        self.arm=arm;self.point=np.asarray(point);self.n=np.asarray(normal);self.nearer=nearer_m;self.stuck=stuck_v;self.lag=lag
        self.rows=deque(maxlen=200);self.count=0;self.v=None;self.deepest=0.;self.go=True
        threading.Thread(target=self.loop,daemon=True).start()
    def depth_mm(self):
        tip=forward_kinematics(self.arm.root(),dict(zip(JOINTS,self.arm.lagged(self.lag))),'pointer_tip')[:3,3]
        return float((self.point-tip)@self.n)*1000+self.nearer*1000
    def loop(self):
        while self.go:
            c=self.depth_mm();self.deepest=max(self.deepest,c)
            raw=(3.41 if c<=0 else 3.41-.46*c if c<1.5 else 2.72-.03*(c-1.5))-self.stuck+np.random.uniform(-.004,.004)
            self.v=raw if self.v is None else self.v+(raw-self.v)*min(1.,.02*FAST/.04)
            self.rows.append((time.monotonic(),True,self.v,raw));self.count+=1;time.sleep(.02/FAST)
    def latest(self):
        at,valid,v,raw=self.rows[-1];return self.count,time.monotonic()-at,valid,v,raw
    def settled(self,seconds=.4):
        time.sleep(seconds/FAST);return float(np.mean([r[2] for r in list(self.rows)[-5:]]))


class CornerCheckTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root=ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot();cls.solver=BoundedIK(cls.root,model_limits(cls.root))
        s=setup();corners=touch.modeled_corners(s,PATCH);_,u,v,_=touch.face_frame(PATCH);R=touch.object_pose(s)[:3,:3];u,v=R@u,R@v
        cls.n=np.cross(u,v);cls.points=check.probe_points(corners,u,v)
        cls.saved={k:getattr(check,k) for k in ('APPROACH_M_S','SEARCH_M_S','RETREAT_M_S')}
        for k,v in cls.saved.items():setattr(check,k,v*FAST)
    @classmethod
    def tearDownClass(cls):
        for k,v in cls.saved.items():setattr(check,k,v)
    def hover(self,point):
        z=-self.n;x=np.cross([0.,1.,0.],z);x/=np.linalg.norm(x);T=np.eye(4);T[:3,:3]=np.column_stack([x,np.cross(z,x),z]);T[:3,3]=point
        q=self.solver.search(T,np.zeros(6),'tool_axis',budget=5.)
        self.assertIsNotNone(q,'no IK for the hover pose');return q
    def run_corner(self,i,nearer,stuck=0.):
        point=self.points[i];arm=Arm(self.root,self.hover(point+self.n*check.HOVER_M));pen=Pen(arm,point,self.n,nearer,stuck)
        try:return check.CornerCheck(arm,pen).corner(point,self.n,touch.CORNER_NAMES[i],3.41),pen,arm
        finally:pen.go=False

    def test_probe_points_sit_inside_the_face(self):
        s=setup();corners=touch.modeled_corners(s,PATCH);_,u,v,_=touch.face_frame(PATCH);R=touch.object_pose(s)[:3,:3];u,v=R@u,R@v
        d=self.points-corners
        self.assertTrue(np.allclose(np.abs(d@u),.005) and np.allclose(np.abs(d@v),.005) and np.allclose(d@self.n,0.,atol=1e-12))
        self.assertLess(np.linalg.norm(self.points.mean(0)-corners.mean(0)),1e-9)

    def test_finds_a_face_nearer_and_further_than_modelled_with_a_barely_touch(self):
        for i,nearer in ((0,.002),(2,-.003)):
            r,pen,arm=self.run_corner(i,nearer)
            self.assertFalse(r['early']);self.assertAlmostEqual(r['offset_m'],nearer,delta=.0004)   # detected within 0.4 mm of first contact
            self.assertLess(pen.deepest,.6)                                                          # never more than 0.6 mm into the spring
            tip=forward_kinematics(self.root,dict(zip(JOINTS,arm.q)),'pointer_tip')[:3,3]
            self.assertAlmostEqual(float((tip-self.points[i])@self.n),check.HOVER_M,delta=1e-4)      # backed out to the hover point

    def test_a_face_much_nearer_is_found_during_the_approach(self):
        r,pen,_=self.run_corner(1,.012)
        self.assertTrue(r['early']);self.assertAlmostEqual(r['offset_m'],.012,delta=.001);self.assertLess(pen.deepest,1.2)

    def test_no_face_and_a_stuck_block_are_reported(self):
        r,_,_=self.run_corner(3,-.012)
        self.assertIsNone(r['offset_m']);self.assertIn('No touch',r['error'])
        with self.assertRaisesRegex(ValueError,'stuck pressed'):self.run_corner(3,0.,stuck=.3)

    def test_stop_holds_the_arm(self):
        point=self.points[0];arm=Arm(self.root,self.hover(point+self.n*check.HOVER_M));pen=Pen(arm,point,self.n,-.02);stop=threading.Event()
        threading.Timer(.5,stop.set).start()
        try:
            with self.assertRaisesRegex(ValueError,'Stopped'):check.CornerCheck(arm,pen,stop).corner(point,self.n,'x',3.41)
            q=np.array(arm.q);time.sleep(.3);self.assertLess(np.max(np.abs(np.array(arm.q)-q)),1e-9)
        finally:pen.go=False


class SummaryAndOffsetTest(unittest.TestCase):
    def test_summary_and_recentre(self):
        text,ok,mean=check.summary([dict(name='a',offset_m=.0008),dict(name='b',offset_m=-.0004)]);self.assertTrue(ok);self.assertAlmostEqual(mean,.0002)
        self.assertFalse(check.summary([dict(name='a',offset_m=.003),dict(name='b',offset_m=.001)])[1])
        self.assertFalse(check.summary([dict(name='a',offset_m=.0),dict(name='b',offset_m=None,error='x')])[1])
        s=setup();n=np.array([-1.,0.,1.])/math.sqrt(2);centre,yaw=check.recentre(s,n,.002)
        self.assertTrue(np.allclose(np.subtract(centre,s['platform']['top_center_m']),n*.002));self.assertEqual(yaw,s['platform']['yaw_deg'])

    def test_offset_switches_off_and_on_and_a_locked_calibration_links_the_camera(self):
        path=Path(tempfile.mkdtemp())/'touch.json'
        self.assertFalse(touch.set_enabled(True,path))
        touch.write_reference(None,None,[.39,0.,.05],1.,dict(patch_id=PATCH),path)
        self.assertTrue(touch.locked(path));self.assertFalse(touch.corrected([.3,0,.03],0.,path)[2])
        self.assertTrue(touch.set_enabled(False,path));self.assertIsNone(touch.active(path));self.assertFalse(touch.locked(path));self.assertIn('OFF',touch.describe(path))
        self.assertTrue(touch.set_enabled(True,path));self.assertTrue(touch.locked(path))
        data=touch.link_camera([.38,.01,.048],-1.,path);self.assertFalse(touch.locked(path))
        self.assertEqual(data['yaw_offset_deg'],2.)
        xyz,yaw,applied=touch.corrected([.38,.01,.048],-1.,path)                       # same camera view: back to the touched pose
        self.assertTrue(applied and np.allclose(xyz,[.39,0.,.05]) and abs(yaw-1.)<1e-9)
        xyz,_,_=touch.corrected([.30,.10,.048],89.,path)                                # platform moved and turned 90°: offset turns with it
        a=math.radians(-1.);local=[math.cos(a)*.01+math.sin(a)*-.01,-math.sin(a)*.01+math.cos(a)*-.01]
        b=math.radians(89.);self.assertTrue(np.allclose(xyz[:2],[.30+math.cos(b)*local[0]-math.sin(b)*local[1],.10+math.sin(b)*local[0]+math.cos(b)*local[1]]))
        touch.set_enabled(False,path);self.assertFalse(touch.corrected([.38,.01,.048],-1.,path)[2])  # off: camera as-is
        touch.set_enabled(True,path)
        with self.assertRaisesRegex(ValueError,'already has'):touch.link_camera([.38,.01,.048],-1.,path)
        touch.move_reference([.39,0.,.052],1.,'check',path);self.assertTrue(np.allclose(touch.corrected([.38,.01,.048],-1.,path)[0],[.39,0.,.052]))


if __name__=='__main__':unittest.main()
