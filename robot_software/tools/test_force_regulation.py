#!/usr/bin/python3
"""Closed-loop synthetic mechanics, limits and latched-fault experiments; no ROS."""
import math
import unittest
from pinchy_force.regulation import NormalReference, RegulationLimits, simulate


class RegulationTests(unittest.TestCase):
    def setUp(self):
        self.limits = RegulationLimits(.45,.55,1.2,.0005,.0002,.001,.001)
        self.r = NormalReference(self.limits);self.r.start('preview','curve','sensor')
        self.sequence = 0

    def step(self, force=.5, **changes):
        self.sequence += 1
        sample = dict(hardware=False,valid=True,force_calibrated=True,age_s=.01,sequence=self.sequence,
                      session_id='sensor',calibration_id='curve',force_n=force,raw_force_n=force,
                      contact=force>.05,state='in_band')
        sample.update(changes)
        return self.r.update(sample,.02)

    def test_normal_sign_and_rate_acceleration_limits(self):
        previous = 0.
        for _ in range(20):
            output = self.step(.8)
            self.assertFalse(output['applied']);self.assertGreater(output['normal_offset_m'],0.)
            self.assertLessEqual(abs(output['normal_speed_m_s']), self.limits.max_speed_m_s)
            self.assertLessEqual(abs(output['normal_speed_m_s']-previous), self.limits.max_acceleration_m_s2*.02+1e-12)
            previous = output['normal_speed_m_s']
        normal = [0., math.sqrt(.5), math.sqrt(.5)]
        displacement = self.r.displacement(normal)
        self.assertAlmostEqual(displacement[1]-displacement[2],0.)

    def test_simulated_compliance_reduces_band_error_without_changing_tangential_progress(self):
        report = simulate();rows = report['samples']
        self.assertFalse(report['hardware_qualified']);self.assertFalse(report['robot_trajectory_validated'])
        self.assertLess(report['peak_offset_m'], self.limits.max_offset_m)
        for a,b in zip(rows,rows[1:]):
            self.assertAlmostEqual((b['tangential_position_m']-a['tangential_position_m'])/(b['time_s']-a['time_s']),.006)
        # Compare against the same surface disturbance with a fixed nominal height.
        controlled = sum(max(0.,abs(r['actual_force_n']-.5)-.05) for r in rows)
        uncorrected = sum(max(0.,abs(1000*r['disturbance_m'])-.05) for r in rows)
        self.assertLess(controlled, uncorrected*.8)

    def test_sensor_failure_identity_changes_and_raw_overload_latch_stop(self):
        for changes in [dict(hardware=True),dict(valid=False),dict(force_calibrated=False),dict(age_s=.1),
                        dict(calibration_id='changed'),dict(session_id='new'),dict(sequence=-1),
                        dict(raw_force_n=1.3),dict(force_n=float('nan'))]:
            self.setUp()
            with self.assertRaises(ValueError):self.step(**changes)
            self.assertEqual(self.r.state,'fault')
            with self.assertRaises(ValueError):self.step()
            with self.assertRaises(ValueError):self.r.start('another','curve','sensor')

    def test_frozen_sensor_missed_deadline_and_stop_cannot_resume(self):
        self.step()
        with self.assertRaises(ValueError):self.step(sequence=1)
        self.setUp()
        with self.assertRaisesRegex(ValueError,'deadline'):self.r.update({},.2)
        self.setUp();self.r.stop('Operator Stop')
        with self.assertRaises(ValueError):self.step()

    def test_contact_loss_and_corridor_exhaustion_bound_inward_travel(self):
        with self.assertRaisesRegex(ValueError,'Contact'):
            for _ in range(100):self.step(0.)
        self.assertLess(abs(self.r.offset), self.limits.max_offset_m)
        self.setUp()
        with self.assertRaisesRegex(ValueError,'corridor'):
            for _ in range(500):self.step(.1,contact=True)
        self.assertLessEqual(abs(self.r.offset), self.limits.max_offset_m)


if __name__ == '__main__':unittest.main()
