#!/usr/bin/python3
"""Batch arithmetic and exact mathematical cache equivalence; no motor access."""
import unittest
import numpy as np
from types import SimpleNamespace
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from test_ik import calibrated_solver
from pinchy_motion.geometry import extrema,_extrema_cached,set_seconds,segment_coefficients
from pinchy_motion.paths import timed_kinematics


class PlanningMathTests(unittest.TestCase):
    def test_batch_fk_and_jacobians_match_scalar_at_limits_and_random_poses(self):
        _,solver=calibrated_solver();rng=np.random.default_rng(338)
        positions=np.vstack([solver.lower,solver.upper,np.zeros(6),rng.uniform(solver.lower,solver.upper,(128,6))])
        arrays=solver.evaluate_many(positions)
        for index,q in enumerate(positions):
            for batch,scalar in zip(arrays,solver.evaluate(q)):
                np.testing.assert_allclose(batch[index],scalar,rtol=1e-13,atol=2e-15)
        self.assertEqual(solver.evaluate_many(np.empty((0,6)))[0].shape,(0,4,4))
        for bad in [np.zeros(6),np.zeros((2,5)),np.full((1,6),np.nan)]:
            with self.assertRaises(ValueError):solver.evaluate_many(bad)

    def test_all_timing_samples_and_acceleration_jacobians_are_preserved(self):
        _,solver=calibrated_solver();scalar=SimpleNamespace(evaluate=solver.evaluate)
        trajectory=RobotTrajectory()
        for index,t in enumerate([0.,.019999999,.04,.063,.11]):
            p=JointTrajectoryPoint(positions=[.01*index]*6,velocities=[.02]*6,accelerations=[.001]*6)
            set_seconds(p,t);trajectory.joint_trajectory.points.append(p)
        for ranged in [False,True]:
            first=list(timed_kinematics(trajectory,scalar,ranged,batch_size=4))
            second=list(timed_kinematics(trajectory,solver,ranged,batch_size=4))
            self.assertEqual(len(first),len(second))
            for a,b in zip(first,second):
                self.assertEqual(a[:2],b[:2])
                for x,y in zip(a[2:],b[2:]):
                    if x is None:self.assertIsNone(y)
                    else:np.testing.assert_allclose(x,y,atol=3e-10,rtol=1e-8)
        with self.assertRaisesRegex(RuntimeError,'Stopped'):list(timed_kinematics(trajectory,solver,True,stop=lambda:True))

    def test_temporal_sample_counts_preserve_legacy_float_boundary_oversampling(self):
        import math
        from pinchy_motion.geometry import seconds,sampled_positions
        _,solver=calibrated_solver();trajectory=RobotTrajectory()
        for t in np.arange(0.,.201,.02):
            p=JointTrajectoryPoint(positions=[0.]*6,velocities=[0.]*6,accelerations=[0.]*6);set_seconds(p,float(t));trajectory.joint_trajectory.points.append(p)
        points=trajectory.joint_trajectory.points
        for ranged in [False,True]:
            count=sum(max(2,math.ceil((seconds(b)-seconds(a))/(.01 if ranged else .02))+1) for a,b in zip(points,points[1:]))
            self.assertGreaterEqual(len(list(timed_kinematics(trajectory,solver,ranged))),count)
        count=1+sum(max(1,math.ceil((seconds(b)-seconds(a))/.02)) for a,b in zip(points,points[1:]))
        self.assertGreaterEqual(len(list(sampled_positions(trajectory))),count)

    def test_time_translation_preserves_exact_controller_polynomial(self):
        def pair(offset):
            points=[]
            for t,q in [(offset+.01,.1),(offset+.03,.102)]:
                p=JointTrajectoryPoint(positions=[q]*6,velocities=[.1]*6,accelerations=[.01]*6)
                set_seconds(p,t);points.append(p)
            return segment_coefficients(*points)
        first=pair(0.);last=pair(90.)
        self.assertEqual(first[0],last[0]);np.testing.assert_array_equal(first[1],last[1])

    def test_extrema_cache_matches_independent_roots_and_cannot_be_modified(self):
        rng=np.random.default_rng(889);_extrema_cached.cache_clear()
        for duration in [1e-5,.02,.2,2.]:
            c=rng.normal(size=(6,6))
            for derivative in [0,1,2]:
                expected=[]
                for row in c:
                    f=np.polynomial.polynomial.polyder(row,m=derivative)
                    roots=np.polynomial.polynomial.polyroots(np.polynomial.polynomial.polyder(f))
                    times=[0.,duration]+[float(r.real) for r in roots if abs(r.imag)<1e-8 and 0<r.real<duration]
                    expected.append(np.polynomial.polynomial.polyval(times,f))
                actual=extrema(c,duration,derivative)
                for x,y in zip(actual,expected):np.testing.assert_array_equal(x,y)
                hits=_extrema_cached.cache_info().hits
                extrema(c.copy(),duration,derivative)
                self.assertEqual(_extrema_cached.cache_info().hits,hits+1)
                with self.assertRaises(ValueError):actual[0][0]=999
                changed=c.copy();changed[0,0]+=.01
                self.assertNotEqual(extrema(changed,duration,derivative)[0][0],actual[0][0]) if derivative==0 else None


if __name__=='__main__':unittest.main()
