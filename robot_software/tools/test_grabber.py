#!/usr/bin/python3
"""Policy and simulated sysfs tests: never writes real PWM or GPIO."""
import json,tempfile,unittest
from pathlib import Path
from pinchy_grabber.control import Configuration,Grabber,MockPWM,default_profile
from pinchy_grabber.pwm import HardwarePWM,discover,PERIOD_NS


class GrabberTests(unittest.TestCase):
    def test_endpoints_hold_release_and_hardware_confirmation(self):
        pwm=MockPWM();g=Grabber(pwm,Configuration(grab=1400,release=1600))
        self.assertFalse(g.status()['pwm_enabled']);self.assertEqual(pwm.writes,[])
        self.assertTrue(g.command('grab')['pwm_enabled']);self.assertEqual(pwm.pulse,1400)
        g.command('hold');self.assertEqual(pwm.writes,[('pulse',1400)])
        g.command('release');self.assertEqual(pwm.pulse,1600);self.assertTrue(pwm.enabled)
        g.command('disable');self.assertFalse(pwm.enabled)
        with self.assertRaisesRegex(ValueError,'confirmation'):g.command('grab',hardware_confirmed=True)

    def test_workspace_profile_preferred_with_packaged_fallback(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);share=root/'install/pinchy_grabber/share/pinchy_grabber'
            share.mkdir(parents=True)
            self.assertEqual(default_profile(share),share/'config/grabber.json')
            (root/'calibration').mkdir();profile=root/'calibration/grabber.json';profile.write_text('{}')
            # A random ancestor calibration file does not identify our workspace.
            self.assertEqual(default_profile(share),share/'config/grabber.json')
            marker=root/'src/pinchy_grabber/package.xml';marker.parent.mkdir(parents=True);marker.write_text('<package/>')
            self.assertEqual(default_profile(share),profile)

    def test_saved_linkage_profile_commands_respect_confirmed_bounds(self):
        root=Path(__file__).resolve().parents[1]
        # Policy fixture: physical calibration can legitimately be revoked.
        config=Configuration(minimum=1200,maximum=1800,grab=1800,release=1200);pwm=MockPWM();grabber=Grabber(pwm,config,True)
        self.assertEqual((config.minimum,config.maximum,config.grab,config.release),(1200,1800,1800,1200))
        grabber.command('grab',hardware_confirmed=True);self.assertEqual(pwm.pulse,1800)
        grabber.command('release',hardware_confirmed=True);self.assertEqual(pwm.pulse,1200)
        for pulse in (1199,1801,2000):
            with self.assertRaises(ValueError):grabber.command('pulse',pulse,True)
        self.assertEqual(pwm.writes,[('pulse',1800),('pulse',1200)])

    def test_uncalibrated_and_interlocked_commands_never_write(self):
        pwm=MockPWM();g=Grabber(pwm,Configuration(),hardware=True)
        for name in ('grab','release'):
            with self.assertRaisesRegex(ValueError,'not calibrated'):g.command(name,hardware_confirmed=True)
        with self.assertRaisesRegex(ValueError,'interlock'):g.command('pulse',1500,True,ready=False)
        for value in (0,499,2501,True,1500.5):
            with self.assertRaises(ValueError):g.command('pulse',value,True)
        self.assertEqual(pwm.writes,[])
        with self.assertRaisesRegex(ValueError,'Mock'):Grabber(pwm,Configuration(mock_only=True),True)

    def test_config_has_no_invented_angles_or_hidden_fields(self):
        root=Path(__file__).resolve().parents[1]/'src/pinchy_grabber/config'
        actual=Configuration.load(root/'grabber.json');self.assertIsNone(actual.grab);self.assertIsNone(actual.release)
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'config.json';base=json.loads((root/'grabber.json').read_text())
            for change in ({'servo_model':'FS90R'},{'frequency_hz':60},{'grab_pulse_us':3000},{'maximum_pulse_us':999},{'minimum_pulse_us':True},{'unexpected':1}):
                p.write_text(json.dumps(dict(base,**change)))
                with self.subTest(change=change),self.assertRaises(ValueError):Configuration.load(p)


class TimedGrabTests(unittest.TestCase):
    def setUp(self):
        self.now=100.;self.pwm=MockPWM()
        self.grabber=Grabber(self.pwm,Configuration(minimum=1200,maximum=1800,grab=1800,release=1200,grab_pwm_seconds=1.),clock=lambda:self.now)
    def test_turns_off_at_deadline_without_any_opening_motion(self):
        g=self.grabber;g.command('grab');self.assertTrue(g.status()['grab_pending'])
        self.now=100.999;self.assertFalse(g.update());self.assertTrue(self.pwm.enabled)
        self.now=101.;self.assertTrue(g.update());self.assertFalse(self.pwm.enabled)
        self.assertEqual(self.pwm.pulse,1800);self.assertEqual(g.state,'grab_pwm_off')
        self.assertEqual(self.pwm.writes,[('pulse',1800),('disable',)])
        self.assertFalse(g.update())
    def test_repeat_hold_bad_command_and_safety_inhibit_cannot_extend_grab(self):
        g=self.grabber;g.command('grab');self.now=100.5
        with self.assertRaisesRegex(ValueError,'already in progress'):g.command('grab')
        g.command('hold')
        for call in (lambda:g.command('pulse',2000),lambda:g.command('release',ready=False),lambda:g.command('invalid')):
            with self.assertRaises(ValueError):call()
        self.assertEqual(g.disable_at,101.)
        self.now=101.;self.assertTrue(g.update());self.assertFalse(self.pwm.enabled)
    def test_release_or_explicit_pulse_cancels_the_previous_deadline(self):
        for command,pulse in [('release',0),('pulse',1500)]:
            with self.subTest(command=command):
                self.setUp();g=self.grabber;g.command('grab');self.now=100.5;g.command(command,pulse)
                self.now=102.;self.assertFalse(g.update());self.assertTrue(self.pwm.enabled)
                self.assertEqual(self.pwm.pulse,1200 if command=='release' else 1500)
    def test_disable_failure_is_retried_without_sending_another_grip_pulse(self):
        g=self.grabber;g.command('grab');disable=self.pwm.disable
        def fail():raise IOError('simulated output failure')
        self.pwm.disable=fail;self.now=101.
        with self.assertRaises(IOError):g.update()
        self.assertEqual(g.disable_at,101.);self.assertTrue(self.pwm.enabled)
        self.pwm.disable=disable;self.assertTrue(g.update());self.assertFalse(self.pwm.enabled)
        self.assertEqual(self.pwm.writes,[('pulse',1800),('disable',)])
    def test_shutdown_disables_incomplete_grab_but_retains_explicit_pulse(self):
        g=self.grabber;g.command('grab');g.close();self.assertFalse(self.pwm.enabled)
        self.setUp();g=self.grabber;g.command('pulse',1500);g.close();self.assertTrue(self.pwm.enabled)
    def test_configuration_duration_is_explicit_and_bounded(self):
        root=Path(__file__).resolve().parents[1];data=json.loads((root/'calibration/grabber.json').read_text())
        self.assertEqual(Configuration.load(root/'calibration/grabber.json').grab_pwm_seconds,1.)
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'grab.json'
            for value in (0,-1,6,float('inf'),True,'1'):
                data['grab_pwm_seconds']=value;p.write_text(json.dumps(data))
                with self.subTest(value=value),self.assertRaises(ValueError):Configuration.load(p)



class HardwarePWMTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name)
        self.real=self.root/'bus/32c0000.pwm/pwm/pwmchip19';self.real.mkdir(parents=True)
        self.chip=self.root/'pwmchip19';self.chip.symlink_to(self.real)
        (self.real/'npwm').write_text('1');(self.real/'export').write_text('');self.channel=self.real/'pwm0';self.channel.mkdir()
        for n,v in [('period',PERIOD_NS),('duty_cycle',0),('enable',0)]: (self.channel/n).write_text(str(v))
        self.model=self.root/'model';self.model.write_text('NVIDIA Jetson Orin Nano Engineering Reference Developer Kit Super')
        self.instances=[]
    def backend(self,**kw):
        pwm=HardwarePWM(33,1000,2000,root=self.root,lock_dir=self.root,model_path=self.model,**dict(pinmux_confirmed=True,**kw));self.instances.append(pwm);return pwm
    def tearDown(self):
        for p in self.instances:p.close()
        self.temp.cleanup()
    def test_controller_discovery_duty_only_update_and_shutdown_hold(self):
        self.assertEqual(discover(33,self.root),self.chip);p=self.backend();self.assertEqual(p.status()['pulse_us'],0)
        writes=[];original=p._write
        def write(n,v):writes.append((n,v));original(n,v)
        p._write=write;p.set_pulse(1400);p.set_pulse(1600)
        self.assertEqual(writes,[('duty_cycle',1400000),('enable',1),('duty_cycle',1600000)])
        p.close();self.assertEqual((self.channel/'enable').read_text(),'1');self.assertEqual((self.channel/'duty_cycle').read_text(),'1600000')
    def test_fresh_zero_period_configures_period_before_any_other_apply(self):
        (self.channel/'period').write_text('0');p=self.backend();original=p._write;writes=[]
        def kernel_write(name,value):
            if name!='period' and int((self.channel/'period').read_text())==0:
                raise OSError(22,'Invalid argument: no period')
            writes.append((name,value));original(name,value)
        p._write=kernel_write
        p.disable();self.assertEqual(writes,[])
        p.set_pulse(1500)
        self.assertEqual(writes,[('period',PERIOD_NS),('duty_cycle',1500000),('enable',1)])
        p.disable();self.assertFalse(p.status()['pwm_enabled'])

    def test_single_owner_and_explicit_adoption(self):
        first=self.backend();first.set_pulse(1400);second=self.backend(adopt_existing=True)
        with self.assertRaisesRegex(RuntimeError,'Another'):second.set_pulse(1600)
        first.close();third=self.backend()
        with self.assertRaisesRegex(RuntimeError,'adopt'):third.set_pulse(1600)
        self.assertEqual((self.channel/'duty_cycle').read_text(),'1400000')
        second.set_pulse(1600);self.assertTrue(second.status()['pwm_enabled']);second.disable();self.assertFalse(second.status()['pwm_enabled'])
    def test_external_period_change_does_not_trigger_reconfiguration(self):
        p=self.backend();p.set_pulse(1400);(self.channel/'period').write_text('10000000')
        with self.assertRaisesRegex(RuntimeError,'changed externally'):p.set_pulse(1600)
        self.assertEqual((self.channel/'duty_cycle').read_text(),'1400000')
    def test_reload_adoption_preserves_output_until_command_and_rejects_invalid_output(self):
        old=self.backend();old.set_pulse(1200);old.close()
        new=self.backend(adopt_existing=True)
        self.assertFalse(new.claimed)
        self.assertEqual(new.status()['pulse_us'],1200)
        self.assertTrue(new.status()['pwm_enabled'])
        new.set_pulse(1800);new.disable();new.close()
        for period,duty in [(10_000_000,1_200_000),(PERIOD_NS,2_100_000)]:
            with self.subTest(period=period,duty=duty):
                for name,value in [('period',period),('duty_cycle',duty),('enable',1)]:
                    (self.channel/name).write_text(str(value))
                invalid=self.backend(adopt_existing=True)
                with self.assertRaisesRegex(RuntimeError,'outside'):invalid.set_pulse(1800)
                self.assertEqual(invalid.status()['period_ns'],period)
                self.assertEqual((self.channel/'duty_cycle').read_text(),str(duty))
                self.assertTrue(invalid.status()['pwm_enabled'])
    def test_no_hardware_constructor_writes_without_pinmux_confirmation(self):
        with self.assertRaisesRegex(RuntimeError,'pinmux'):HardwarePWM(33,1000,2000,root=self.root,lock_dir=self.root,model_path=self.model)
        self.assertEqual((self.channel/'enable').read_text(),'0')


if __name__=='__main__':unittest.main()
