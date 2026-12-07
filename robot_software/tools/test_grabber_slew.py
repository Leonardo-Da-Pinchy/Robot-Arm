#!/usr/bin/python3
"""Deterministic command ramps on MockPWM only; no physical outputs."""
import json,tempfile,unittest
from pathlib import Path
from pinchy_grabber.control import Configuration,Grabber,MockPWM


class SlewTests(unittest.TestCase):
    def setUp(self):
        self.now=0.;self.pwm=MockPWM();self.pwm.set_pulse(1200)
        self.g=Grabber(self.pwm,Configuration(minimum=1200,maximum=1800,grab=1800,release=1200,grab_pwm_seconds=1.,slew_us_per_second=300.),clock=lambda:self.now)
    def advance(self,seconds):
        for _ in range(round(seconds/.02)):
            self.now+=.02;self.g.update()
    def test_grab_takes_two_seconds_then_keeps_original_one_second_cutoff(self):
        self.g.command('grab');self.assertEqual(self.pwm.pulse,1200);self.assertTrue(self.g.status()['grab_pending'])
        self.advance(1.);self.assertAlmostEqual(self.pwm.pulse,1500,delta=1)
        self.advance(1.);self.assertEqual(self.pwm.pulse,1800);self.assertIsNone(self.g.ramp)
        self.advance(.9);self.assertTrue(self.pwm.enabled)
        self.advance(.12);self.assertFalse(self.pwm.enabled)
        pulses=[x[1] for x in self.pwm.writes if x[0]=='pulse'];self.assertTrue(all(0<=b-a<=7 for a,b in zip(pulses,pulses[1:])))
    def test_restored_saved_grab_is_direct_one_second_then_off(self):
        root=Path(__file__).resolve().parents[1]
        self.g.config=Configuration.load(root/'calibration/grabber.json')
        self.pwm.set_pulse(self.g.config.minimum)
        self.g.command('grab')
        self.assertEqual(self.pwm.pulse,1800);self.assertIsNone(self.g.ramp)
        self.advance(.98);self.assertTrue(self.pwm.enabled)
        self.advance(.04);self.assertFalse(self.pwm.enabled)
        self.assertEqual(self.pwm.pulse,1800)
        self.g.command('release')
        self.assertEqual(self.pwm.pulse,1200);self.assertTrue(self.pwm.enabled)
        self.assertIsNone(self.g.ramp)

    def test_release_reverses_gradually_and_holds_destination(self):
        self.pwm.set_pulse(1800);self.g.command('release');self.advance(1.)
        self.assertAlmostEqual(self.pwm.pulse,1500,delta=1);self.advance(1.)
        self.assertEqual(self.pwm.pulse,1200);self.assertTrue(self.pwm.enabled);self.assertEqual(self.g.state,'release')
    def test_off_cancels_immediately_and_never_resumes_ramp(self):
        self.g.command('grab');self.advance(.5);pulse=self.pwm.pulse;self.g.command('disable');self.advance(4.)
        self.assertFalse(self.pwm.enabled);self.assertEqual(self.pwm.pulse,pulse);self.assertIsNone(self.g.ramp)
    def test_fault_freezes_ramp_but_keeps_timed_grab_cutoff(self):
        self.g.command('grab');self.advance(.5);pulse=self.pwm.pulse
        with self.assertRaisesRegex(RuntimeError,'interlock'):self.g.update(ready=False)
        self.advance(1.);self.assertEqual(self.pwm.pulse,pulse)
        self.advance(2.);self.assertFalse(self.pwm.enabled)
    def test_delayed_loop_does_not_jump_or_extend_cutoff(self):
        self.g.command('grab');self.now=1.;self.g.update();self.assertLessEqual(self.pwm.pulse,1215)
        self.now=3.
        with self.assertRaisesRegex(RuntimeError,'did not finish'):self.g.update()
        self.assertFalse(self.pwm.enabled);self.assertIsNone(self.g.ramp)
    def test_invalid_or_repeated_commands_do_not_change_the_ramp(self):
        self.g.command('grab');deadline=self.g.disable_at
        for call in [lambda:self.g.command('grab'),lambda:self.g.command('pulse',1801),lambda:self.g.command('release',ready=False)]:
            with self.assertRaises(ValueError):call()
        self.assertEqual(self.g.disable_at,deadline);self.assertEqual(self.g.ramp['target'],1800)
    def test_slow_ramp_cannot_turn_timed_grab_into_long_powered_hold(self):
        from dataclasses import replace
        self.g.config=replace(self.g.config,slew_us_per_second=10.)
        with self.assertRaisesRegex(ValueError,'five-second'):self.g.command('grab')
        self.assertIsNone(self.g.ramp);self.assertIsNone(self.g.disable_at)
        self.assertEqual(self.pwm.writes,[('pulse',1200)])

    def test_unknown_first_position_is_explicit_direct_reference_not_false_feedback(self):
        pwm=MockPWM();g=Grabber(pwm,self.g.config,clock=lambda:self.now);g.command('pulse',1500)
        self.assertEqual(pwm.pulse,1500);self.assertFalse(g.status()['position_feedback_available'])
    def test_profile_validation_and_confirmed_open_grip_endpoints(self):
        root=Path(__file__).resolve().parents[1];profile=root/'calibration/grabber.json';data=json.loads(profile.read_text())
        config=Configuration.load(profile);self.assertEqual((config.minimum,config.release,config.grab,config.maximum),(1200,1200,1800,1800));self.assertIsNone(config.slew_us_per_second)
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'profile.json'
            for v in [-1,0,True,'300',float('inf'),10001]:
                p.write_text(json.dumps(dict(data,slew_us_per_second=v)))
                with self.assertRaises(ValueError):Configuration.load(p)


if __name__=='__main__':unittest.main(verbosity=2)
