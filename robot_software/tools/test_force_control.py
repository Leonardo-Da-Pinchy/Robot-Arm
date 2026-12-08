#!/usr/bin/python3
"""Conditional nib contacts and exact trajectory split; no hardware or ROS nodes."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock
import numpy as np
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from pinchy_motion.force_control import check_contact,split_approach,trajectory_sampler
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


if __name__=='__main__':unittest.main()
