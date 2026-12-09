#!/usr/bin/python3
"""Pen-up approach / force stroke split: the approach goal ends exactly at rest.

Regression for the intermittent 'Controller rejected job operation'
(arm_controller: 'Velocity of last trajectory point ... is not zero'): the
final rescale=False check multiplied every point time by a factor up to
1+1e-6, moving the approach/stroke junction (87 ns at 8 s) past the split
tolerance, so the approach goal ended one point early while still moving.
"""
import unittest
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from pinchy_bringup.control_contract import JOINTS
from pinchy_motion.force_control import split_approach
from pinchy_motion.geometry import prepare_trajectory,seconds,set_seconds
from pinchy_motion.paths import concatenate

LIMITS={n:dict(lower=-10.,upper=10.,velocity=1.,acceleration=100.) for n in JOINTS}


def trajectory(samples):
    result=RobotTrajectory();result.joint_trajectory.joint_names=list(JOINTS)
    for t,q,v in samples:
        p=JointTrajectoryPoint(positions=[float(q)]*6,velocities=[float(v)]*6,accelerations=[0.]*6);set_seconds(p,t)
        result.joint_trajectory.points.append(p)
    return result


def at_limit(excess):
    # Rest-to-rest quintic: peak speed 1.875*d/T. Make 1.05*peak/limit = 1+excess.
    duration=8.114329847;distance=(1+excess)/1.05*duration/1.875
    return trajectory([(0.,0.,0.),(duration,distance,0.)])


class ValidationKeepsTimes(unittest.TestCase):
    def test_factor_within_tolerance_keeps_times_and_derivatives(self):
        original=at_limit(1e-8)
        checked=prepare_trajectory(original,LIMITS,rescale=False)
        for a,b in zip(original.joint_trajectory.points,checked.joint_trajectory.points):
            self.assertEqual((a.time_from_start.sec,a.time_from_start.nanosec),(b.time_from_start.sec,b.time_from_start.nanosec))
            self.assertEqual(list(a.velocities),list(b.velocities));self.assertEqual(list(a.accelerations),list(b.accelerations))

    def test_beyond_tolerance_still_rejects(self):
        with self.assertRaisesRegex(ValueError,'exceeds joint timing limits'):prepare_trajectory(at_limit(1e-5),LIMITS,rescale=False)

    def test_rescale_true_unchanged(self):
        checked=prepare_trajectory(at_limit(.01),LIMITS)
        self.assertAlmostEqual(seconds(checked.joint_trajectory.points[-1]),8.114329847*1.05,places=6)  # at least the 5% margin


class Split(unittest.TestCase):
    def combined(self):
        approach=trajectory([(0.,0.,0.),(4.010403837,.4,-5.075e-5),(8.114329847,.5,0.)])
        stroke=trajectory([(0.,.5,0.),(.02,.5001,-2.026e-3),(1.,.6,0.)])
        return concatenate([approach,stroke]),dict(trace_start_s=8.114329847)

    def test_approach_ends_at_rest_and_stroke_restarts_at_zero(self):
        combined,summary=self.combined()
        checked=prepare_trajectory(combined,LIMITS,rescale=False)  # the final check no longer shifts the junction
        approach,stroke=split_approach(checked,summary)
        end=approach.joint_trajectory.points[-1]
        self.assertEqual(list(end.velocities),[0.]*6);self.assertEqual(seconds(stroke.joint_trajectory.points[0]),0.)
        self.assertEqual(list(end.positions),list(stroke.joint_trajectory.points[0].positions))

    def test_shifted_junction_is_a_planning_error_not_a_moving_goal(self):
        combined,summary=self.combined()
        for p in combined.joint_trajectory.points:set_seconds(p,seconds(p)*(1+1.07e-8))  # the former drift
        with self.assertRaisesRegex(ValueError,'does not end at rest'):split_approach(combined,summary)


if __name__=='__main__':unittest.main(verbosity=2)
