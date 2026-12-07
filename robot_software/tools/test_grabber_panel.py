#!/usr/bin/python3
"""Offscreen Qt + real ROS service on MockPWM; no physical device access."""
import json,os,tempfile,time,unittest
from pathlib import Path
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import rclpy
from std_msgs.msg import String
from python_qt_binding.QtWidgets import QApplication
from pinchy_grabber.node import GrabberNode
from pinchy_grabber.panel import GrabberPanel


class GrabberPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])
    def setUp(self):
        self.folder=tempfile.TemporaryDirectory();config=Path(self.folder.name)/'mock.json'
        config.write_text(json.dumps(dict(schema_version=1,servo_model='FS90',frequency_hz=50,minimum_pulse_us=1200,maximum_pulse_us=1800,grab_pulse_us=1800,release_pulse_us=1200,grab_pwm_seconds=1.,mock_only=True)))
        rclpy.init(args=['--ros-args','-p','config_file:='+str(config)],domain_id=218)
        self.server=GrabberNode();self.node=rclpy.create_node('grabber_panel_test');self.window=GrabberPanel(self.node)
        self.window.timer.stop();self.window.executor.add_node(self.server)
        self.until(lambda:self.window.grab_button.isEnabled())
    def tearDown(self):
        self.window.close();self.window.executor.shutdown();self.server.grabber.close()
        self.node.destroy_node();self.server.destroy_node();rclpy.shutdown();self.folder.cleanup()
    def until(self,predicate,seconds=3):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            self.window.refresh();self.app.processEvents()
            if predicate():return
            time.sleep(.005)
        self.fail(self.window.state.text()+' / '+self.window.message.text())
    def test_no_output_on_open_or_edit_and_server_bounds(self):
        self.assertFalse(self.server.grabber.backend.enabled)
        self.window.pulse.setValue(1700);self.window.refresh();self.assertFalse(self.server.grabber.backend.enabled)
        self.assertEqual((self.window.pulse.minimum(),self.window.pulse.maximum()),(1200,1800))
        self.window.pulse.setValue(2000);self.assertEqual(self.window.pulse.value(),1800)
    def test_grab_release_custom_and_off_via_existing_server(self):
        w=self.window;w.grab_button.click();self.until(lambda:w.status.get('grab_pending'))
        self.assertFalse(w.grab_button.isEnabled());self.assertEqual(self.server.grabber.backend.pulse,1800)
        self.until(lambda:w.status.get('state')=='grab_pwm_off');self.assertFalse(self.server.grabber.backend.enabled)
        w.release_button.click();self.until(lambda:w.status.get('state')=='release')
        self.assertEqual(self.server.grabber.backend.pulse,1200);self.assertTrue(self.server.grabber.backend.enabled)
        w.pulse.setValue(1500);w.apply.click();self.until(lambda:w.status.get('state')=='holding_pulse')
        self.assertEqual(self.server.grabber.backend.pulse,1500)
        w.off_button.click();self.until(lambda:w.status.get('state')=='disabled');self.assertFalse(self.server.grabber.backend.enabled)
        w.show();self.app.processEvents();w.grab().save('/tmp/pinchy-grabber-panel-test.png')
    def test_mode_stale_and_arm_interlock_block_motion_but_off_remains(self):
        w=self.window;w.hardware=True;w.refresh();self.assertFalse(w.grab_button.isEnabled());w.command('grab');self.assertFalse(self.server.grabber.backend.enabled)
        w.hardware=False;w.status_at=0;w.command('pulse');self.assertFalse(self.server.grabber.backend.enabled)
        w.status_at=time.monotonic();w.status.update(require_arm_ready=True,arm_ready=False);w.refresh()
        self.assertFalse(w.apply.isEnabled());self.assertFalse(w.release_button.isEnabled());self.assertTrue(w.off_button.isEnabled())
    def test_backend_error_retains_pwm_off_without_pulse_bounds(self):
        w=self.window;w.on_status(String(data=json.dumps(dict(hardware=False,state='unknown',pwm_enabled=None))))
        self.assertFalse(w.ready());self.assertTrue(w.matching());w.command('disable')
        self.until(lambda:self.server.grabber.state=='disabled')

    def test_confirmed_profile_gui_grab_three_seconds_then_release_fully_open(self):
        from pinchy_grabber.control import Configuration
        root=Path(__file__).resolve().parents[1]
        self.server.grabber.config=Configuration.load(root/'calibration/grabber.json')
        self.server.publish_status();w=self.window
        self.until(lambda:w.status.get('grab_pwm_seconds')==1.)
        self.assertEqual(w.pulse.minimum(),1200);self.assertEqual(w.pulse.maximum(),1800)
        self.assertTrue(w.release_button.isEnabled())
        w.grab_button.click();self.until(lambda:w.status.get('grab_pending'))
        self.assertEqual(self.server.grabber.backend.pulse,1800)
        self.until(lambda:w.status.get('state')=='grab_pwm_off',seconds=4)
        self.assertFalse(self.server.grabber.backend.enabled)
        self.until(lambda:w.release_button.isEnabled());w.release_button.click()
        self.until(lambda:w.status.get('state')=='release')
        self.assertEqual(self.server.grabber.backend.pulse,1200)
        w.off_button.click();self.until(lambda:w.status.get('state')=='disabled')

    def test_server_slew_publishes_progress_and_off_interrupts_without_resuming(self):
        from dataclasses import replace
        self.server.grabber.command('pulse',1500)
        self.server.grabber.config=replace(self.server.grabber.config,slew_us_per_second=300.)
        w=self.window;w.pulse.setValue(1800);w.apply.click()
        self.until(lambda:w.status.get('moving'))
        self.assertEqual(w.status['target_pulse_us'],1800)
        self.until(lambda:self.server.grabber.backend.pulse>=1600)
        self.assertLess(self.server.grabber.backend.pulse,1800)
        w.off_button.click();self.until(lambda:w.status.get('state')=='disabled')
        end=time.monotonic()+1.2
        while time.monotonic()<end:w.refresh();self.app.processEvents();time.sleep(.01)
        self.assertFalse(self.server.grabber.backend.enabled)

    def test_closing_window_does_not_release_or_disable_server(self):
        w=self.window;w.release_button.click();self.until(lambda:w.status.get('state')=='release');w.close()
        self.assertTrue(self.server.grabber.backend.enabled);self.assertEqual(self.server.grabber.backend.pulse,1200)


if __name__=='__main__':unittest.main(verbosity=2)
