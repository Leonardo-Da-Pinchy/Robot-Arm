#!/usr/bin/python3
"""Conditional nib contacts and exact trajectory split; no hardware or ROS nodes."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock
import numpy as np
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from pinchy_motion.force_control import check_contact,split_approach,trajectory_sampler,referenced,free_air
from pinchy_motion.geometry import set_seconds
from pinchy_motion.tool_payload import PAYLOAD_ID


class ForcePreviewTests(unittest.TestCase):
    def test_only_small_nib_table_contact_is_accepted(self):
        pose=np.eye(4);pose[2,3]=-.0005
        def reject(response):raise RuntimeError('collision rejected')
        server=NS(ik_solver=NS(evaluate=lambda q:(pose,None,None)),check_validity_response=reject)
        contact=NS(contact_body_1=PAYLOAD_ID,contact_body_2='calibrated_table_patch',header=NS(frame_id='base_link'),depth=.0005,position=NS(x=0.,y=0.,z=0.))
        response=NS(valid=False,contacts=[contact],constraint_result=[])
        check_contact(server,[0.]*6,response,0.)
        for attribute,value in [('contact_body_1','pen_holder_link'),('contact_body_2','pen_rack'),('depth',.003)]:
            previous=getattr(contact,attribute);setattr(contact,attribute,value)
            with self.assertRaises(RuntimeError):check_contact(server,[0.]*6,response,0.)
            setattr(contact,attribute,previous)
        contact.position.x=.02
        with self.assertRaises(RuntimeError):check_contact(server,[0.]*6,response,0.)

    def test_approach_split_preserves_polynomial_and_shared_endpoint(self):
        trajectory=RobotTrajectory();trajectory.joint_trajectory.joint_names=['a','b','c','d','e','f']
        for index in range(5):
            p=JointTrajectoryPoint(positions=[index*.01]*6,velocities=[0.]*6,accelerations=[0.]*6);set_seconds(p,float(index));trajectory.joint_trajectory.points.append(p)
        approach,stroke=split_approach(trajectory,dict(trace_start_s=2.))
        self.assertEqual(approach.joint_trajectory.points[-1].positions,stroke.joint_trajectory.points[0].positions)
        original=trajectory_sampler(trajectory);shifted=trajectory_sampler(stroke)
        for t in np.linspace(0,2,21):np.testing.assert_allclose(original(t+2),shifted(t),atol=1e-12)


class PressureThresholdTests(unittest.TestCase):
    """December 9 (night): touch from the pre-stroke reading, load limits from free air."""
    def request(self):
        return NS(contact_below_v=0.,target_high_v=0.,target_low_v=0.,overload_below_v=0.,press_after_touch_m=0.)

    def test_band_mode_holds_in_the_spring_plateau_and_presses_after_touch(self):
        r=referenced(self.request(),3.41,3.41)
        self.assertAlmostEqual(r.contact_below_v,3.31);self.assertAlmostEqual(r.target_high_v,2.91)
        self.assertAlmostEqual(r.target_low_v,2.51);self.assertAlmostEqual(r.overload_below_v,2.41)
        self.assertAlmostEqual(r.press_after_touch_m,.0015)
        self.assertAlmostEqual(referenced(self.request(),3.41,3.41,press=.0005).press_after_touch_m,.0005)

    def test_touch_mode_holds_just_past_touch(self):
        r=referenced(self.request(),3.41,3.41,hold='touch')
        self.assertAlmostEqual(r.target_high_v,3.29);self.assertAlmostEqual(r.press_after_touch_m,.001)

    def test_a_stuck_block_moves_touch_but_not_the_load_limits(self):
        r=referenced(self.request(),3.18,3.41)
        self.assertAlmostEqual(r.contact_below_v,3.08);self.assertAlmostEqual(r.target_high_v,2.91)
        self.assertAlmostEqual(r.target_low_v,2.51);self.assertAlmostEqual(r.overload_below_v,2.41)

    def test_a_block_stuck_near_the_load_limits_is_refused(self):
        with self.assertRaisesRegex(RuntimeError,'stuck pressed'):referenced(self.request(),2.55,3.41)

    def test_free_air_uses_the_sensor_nominal_only_when_plausible(self):
        self.assertAlmostEqual(free_air(dict(nominal_excitation_v=3.41),3.2),3.41)
        self.assertAlmostEqual(free_air(dict(nominal_excitation_v=5.),3.2),3.2)
        self.assertAlmostEqual(free_air({},3.2),3.2)


if __name__=='__main__':unittest.main()
