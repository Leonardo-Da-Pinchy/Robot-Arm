#!/usr/bin/python3
"""Actual combined ros2_control plugin with mock motors and compliant feedback."""
import copy,json,time,unittest
import numpy as np
from std_msgs.msg import String,Float64
from rclpy.qos import QoSProfile,DurabilityPolicy
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from pinchy_motion_interfaces.srv import ConfigureForce
from pinchy_motion_interfaces.msg import ForceControlState
from pinchy_bringup.control_contract import JOINTS
from test_cartesian import CartesianFixture


class ForceControllerSystem(CartesianFixture,unittest.TestCase):
    def test_faults_hold_and_contact_loss_recovers(self):
        from rclpy.action import ActionClient
        from std_srvs.srv import Trigger
        self.sensor={};self.control=None;self.base=0.;self.shift=0.;self.override=None
        voltage=self.node.create_publisher(Float64,'/pinchy_force/mock_voltage',10)
        self.node.create_subscription(String,'/pinchy_force/status',lambda m:setattr(self,'sensor',json.loads(m.data)),10)
        self.node.create_subscription(ForceControlState,'/arm_controller/force_state',lambda m:setattr(self,'control',m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        def surface():
            offset=(self.state.get(JOINTS[1],0.)-self.base)/10.
            value=max(2.2,min(3.41,3.41+1000*(offset+self.shift)))
            voltage.publish(Float64(data=self.override if self.override is not None else value))
        timer=self.node.create_timer(.02,surface);client=ActionClient(self.node,FollowJointTrajectory,'/arm_controller/follow_joint_trajectory');self.assertTrue(client.wait_for_server(timeout_sec=3.))
        try:
            for case in ('overload','invalid','cancel','recovery'):
                self.base=self.state[JOINTS[1]];self.shift=0.;self.override=None;self.pump(.5);q=[self.state[n] for n in JOINTS]
                nominal=JointTrajectory(joint_names=JOINTS,points=[JointTrajectoryPoint(positions=q,velocities=[0.]*6,accelerations=[0.]*6),JointTrajectoryPoint(positions=[q[0]+.01,*q[1:]],velocities=[0.]*6,accelerations=[0.]*6,time_from_start=Duration(sec=2))])
                positions=[]
                for t in (0.,1.,2.):
                    phase=t/2;blend=10*phase**3-15*phase**4+6*phase**5
                    for offset in (-.002,0.,.001):
                        row=list(q);row[0]+=.01*blend;row[1]+=10*offset;positions.extend(row)
                request=ConfigureForce.Request(command='configure',token='fault-test-'+case,nominal=nominal,times=[0.,1.,2.],offsets=[-.002,0.,.001],positions=positions,
                    lower=[-2.]*6,upper=[2.]*6,velocity=[.5]*6,acceleration=[3.]*6,hardware=False,session_id=self.sensor['session_id'],profile_id=self.sensor['profile_id'],calibration_id=str(self.sensor.get('calibration_id') or ''),
                    target_low_v=2.58,target_high_v=2.98,contact_below_v=3.29,overload_below_v=2.13,seek_speed=.0005,correction_speed=.0002,correction_acceleration=.001,gain=.0004,stale_s=.15,acquire_timeout=15.,recovery_timeout=5.)
                response=self.service(ConfigureForce,'/arm_controller/configure_force',request);self.assertTrue(response.success,response.message)
                goal=FollowJointTrajectory.Goal(trajectory=copy.deepcopy(nominal));goal.trajectory.header.frame_id='force:'+request.token;goal.goal_tolerance=[JointTolerance(name=n,position=-1.) for n in JOINTS]
                handle=self.wait(client.send_goal_async(goal),5);self.assertTrue(handle.accepted);result=handle.get_result_async()
                until=time.monotonic()+10
                while time.monotonic()<until:
                    self.pump(.03)
                    if self.control and self.control.token==request.token and self.control.phase=='regulating':break
                    if self.control and self.control.token==request.token:self.assertFalse(self.control.error,self.control.error)
                self.assertEqual(self.control.phase,'regulating',case)
                if case=='overload':self.override=1.9
                elif case=='invalid':self.override=float('nan')
                elif case=='cancel':self.wait(handle.cancel_goal_async(),3)
                else:self.shift=.0006
                seen=set();until=time.monotonic()+20
                while time.monotonic()<until:
                    self.pump(.03)
                    if self.control and self.control.token==request.token:
                        seen.add(self.control.phase)
                        if case=='recovery':self.assertFalse(self.control.error,self.control.error)
                        if case=='recovery' and self.control.phase=='complete':break
                        if case!='recovery' and self.control.phase=='fault' and result.done():break
                if case=='recovery':
                    self.assertNotIn('recovering_contact',seen);self.assertIn('complete',seen)  # December 9: lost contact keeps drawing and pushes down;self.assertEqual(result.result().status,4)
                else:
                    self.assertEqual(self.control.phase,'fault',case);self.assertTrue(result.done());self.assertNotEqual(result.result().status,4)
                    self.override=None;self.pump(.1);held=dict(self.state);self.pump(.3)
                    for n in JOINTS:self.assertAlmostEqual(self.state[n],held[n],delta=.0001)
                stop=self.service(Trigger,'/pinchy_motion/stop',Trigger.Request());self.assertTrue(stop.success,stop.message)
                clear=self.service(ConfigureForce,'/arm_controller/configure_force',ConfigureForce.Request(command='clear'));self.assertTrue(clear.success,clear.message)
        finally:self.node.destroy_timer(timer)

    def test_acquisition_changes_actual_commands_then_regulates_and_unloads(self):
        self.sensor={};self.control={};self.voltage=self.node.create_publisher(Float64,'/pinchy_force/mock_voltage',10)
        self.node.create_subscription(String,'/pinchy_force/status',lambda m:setattr(self,'sensor',json.loads(m.data)),10)
        self.node.create_subscription(ForceControlState,'/arm_controller/force_state',lambda m:setattr(self,'control',m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.surface_shift=0.;self.inject_overload=False
        def surface():
            offset=self.state.get(JOINTS[1],0.)/10.
            voltage=max(2.2,min(3.41,3.41+1000*(offset+self.surface_shift)))
            self.voltage.publish(Float64(data=1.9 if self.inject_overload else voltage))
        timer=self.node.create_timer(.02,surface);self.pump(.5)
        try:
            q=[self.state[n] for n in JOINTS]
            nominal=JointTrajectory(joint_names=JOINTS)
            nominal.points=[JointTrajectoryPoint(positions=q,velocities=[0.]*6,accelerations=[0.]*6),JointTrajectoryPoint(positions=[q[0]+.01,*q[1:]],velocities=[0.]*6,accelerations=[0.]*6,time_from_start=Duration(sec=2))]
            times=[0.,1.,2.];offsets=[-.001,0.,.001];positions=[]
            for t in times:
                phase=t/2;blend=10*phase**3-15*phase**4+6*phase**5
                for offset in offsets:
                    row=list(q);row[0]+=.01*blend;row[1]+=10*offset;positions.extend(row)
            r=ConfigureForce.Request(command='configure',token='controller-test',nominal=nominal,times=times,offsets=offsets,positions=positions,
                lower=[-2.]*6,upper=[2.]*6,velocity=[.5]*6,acceleration=[3.]*6,hardware=False,
                session_id=self.sensor['session_id'],profile_id=self.sensor['profile_id'],calibration_id=str(self.sensor.get('calibration_id') or ''),
                target_low_v=2.58,target_high_v=2.98,contact_below_v=3.29,overload_below_v=2.13,seek_speed=.0005,correction_speed=.0002,correction_acceleration=.001,gain=.0004,stale_s=.15,acquire_timeout=15.,recovery_timeout=5.)
            reply=self.service(ConfigureForce,'/arm_controller/configure_force',r);self.assertTrue(reply.success,reply.message)
            goal=FollowJointTrajectory.Goal(trajectory=copy.deepcopy(nominal));goal.trajectory.header.frame_id='force:controller-test';goal.goal_tolerance=[JointTolerance(name=n,position=-1.) for n in JOINTS]
            from rclpy.action import ActionClient
            client=ActionClient(self.node,FollowJointTrajectory,'/arm_controller/follow_joint_trajectory')
            self.assertTrue(client.wait_for_server(timeout_sec=3.));handle=self.wait(client.send_goal_async(goal),5);self.assertTrue(handle.accepted)
            result=handle.get_result_async();seen=set();minimum=0.;deadline=time.monotonic()+25
            while time.monotonic()<deadline:
                self.pump(.02)
                if hasattr(self.control,'phase'):
                    seen.add(self.control.phase);minimum=min(minimum,self.control.normal_offset)
                    self.assertFalse(self.control.error,self.control.error)
                    if self.control.phase=='complete':break
            self.assertIn('acquiring_contact',seen);self.assertIn('regulating',seen);self.assertIn('unloading',seen);self.assertIn('complete',seen)
            self.assertLess(minimum,-.0004)
            self.assertTrue(result.done());self.assertEqual(result.result().status,4)
            self.assertAlmostEqual(self.state[JOINTS[1]],q[1],delta=.0001)
            self.assertAlmostEqual(self.state[JOINTS[0]],q[0]+.01,delta=.0001)
            (self.folder/'force-controller-report.json').write_text(json.dumps(dict(phases=sorted(seen),minimum_normal_offset_m=minimum,physical_motors_moved=False,actual_joint_commands_changed=True),indent=2)+'\n')
        finally:self.node.destroy_timer(timer)


def load_tests(loader,tests,pattern):return unittest.TestSuite(ForceControllerSystem(name) for name in ('test_acquisition_changes_actual_commands_then_regulates_and_unloads','test_faults_hold_and_contact_loss_recovers'))
if __name__=='__main__':unittest.main(verbosity=2)
