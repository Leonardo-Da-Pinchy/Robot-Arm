#!/usr/bin/python3
"""Pressure signal, dropout and bounded correction recommendations; no I/O."""
import unittest,copy,math
from pinchy_force.policy import profile,PressureSignal,AxialRecommendation

class PressureTests(unittest.TestCase):
    def setUp(self):self.now=0.;self.p=profile();self.s=PressureSignal(self.p,lambda:self.now);self.seq=0
    def sample(self,v,seconds=.02):self.now+=seconds;self.seq+=1;self.s.update(v,self.seq);return self.s.snapshot()
    def settle(self,v):
        for _ in range(40):r=self.sample(v)
        return r
    def test_unloaded_pressed_released_and_hysteresis(self):
        self.assertEqual(self.settle(3.43)['state'],'no_contact')
        r=self.settle(2.8);self.assertTrue(r['contact']);self.assertEqual(r['state'],'in_band');self.assertIsNone(r['force_n'])
        self.assertEqual(self.settle(3.43)['state'],'no_contact')
    def test_direction_sign_for_pen_z(self):
        self.assertEqual(self.settle(3.43)['recommendation'],'closer')
        self.assertEqual(self.settle(2.4)['recommendation'],'further')
    def test_overload_bypasses_filter_and_debounce(self):
        self.settle(3.43);self.assertEqual(self.sample(1.99)['state'],'overload')
    def test_stale_and_repeated_sequence_cannot_retain_contact(self):
        self.settle(2.8);self.now+=.16;self.assertFalse(self.s.snapshot()['valid'])
        self.s.update(2.8,self.seq);self.assertFalse(self.s.snapshot()['contact'])
    def test_nonfinite_rail_short_and_invalid_adc_fail(self):
        for v in [float('nan'),float('inf'),0.,4.096,-1.]:
            self.assertFalse(self.sample(v)['valid'])
        self.seq+=1;self.s.update(2.8,self.seq,valid=False);self.assertFalse(self.s.snapshot()['valid'])
    def test_short_noise_does_not_detect_seating(self):
        self.settle(3.43);self.sample(3.0);self.assertFalse(self.s.snapshot()['contact'])
        self.settle(3.43);self.assertFalse(self.s.snapshot()['contact'])
    def test_offset_speed_acceleration_are_bounded_and_never_applied(self):
        r=self.settle(3.43);a=AxialRecommendation(self.p);last=0.
        for _ in range(50):
            out=a.update(r,.02);self.assertFalse(out['applied']);self.assertLessEqual(abs(a.velocity),self.p['max_speed_m_s']);self.assertLessEqual(abs(a.velocity-last),self.p['max_acceleration_m_s2']*.02+1e-12);last=a.velocity
        self.assertGreater(a.offset,0.)
        with self.assertRaisesRegex(ValueError,'deadline'):a.update(r,.2)
    def test_outward_correction_and_travel_exhaustion(self):
        r=self.settle(2.4);a=AxialRecommendation(self.p)
        a.update(r,.02);self.assertLess(a.offset,0.)
        with self.assertRaisesRegex(ValueError,'exhausted'):
            for _ in range(1000):a.update(r,.02)
        self.assertLessEqual(abs(a.offset),self.p['max_offset_m'])
    def test_failure_never_integrates_a_new_offset(self):
        a=AxialRecommendation(self.p)
        with self.assertRaises(ValueError):a.update(self.s.snapshot(),.02)
        self.assertEqual(a.offset,0.)
    def test_profile_is_explicitly_unqualified(self):self.assertFalse(self.p['hardware_qualified'])

    def test_contact_debounce_restarts_after_acquisition_outage(self):
        self.settle(2.8);self.assertTrue(self.s.snapshot()['contact'])
        self.sample(2.8,seconds=.2)
        self.assertFalse(self.s.snapshot()['contact'])
        for _ in range(5):self.sample(2.8)
        self.assertTrue(self.s.snapshot()['contact'])

if __name__=='__main__':unittest.main()
