#!/usr/bin/python3
"""Live DDS + CLI grabber checks on MockPWM only; never hardware PWM."""
import json,os,signal,subprocess,tempfile,time,unittest
from pathlib import Path
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String
from control_msgs.msg import JointTrajectoryControllerState
from pinchy_motion_interfaces.srv import GrabberCommand
from pinchy_bringup.control_contract import SAFETY_STATUS,CONTROLLER_STATE

ROOT=Path(__file__).resolve().parents[1]


class GrabberSystem(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder=Path(tempfile.mkdtemp(prefix='grabber-mock-tests-'));print('Artifacts:',cls.folder,flush=True)
        cls.env=dict(os.environ,ROS_DOMAIN_ID='214',ROS_LOG_DIR=str(cls.folder/'ros_logs'))
        cls.log=(cls.folder/'server.log').open('w')
        cls.process=subprocess.Popen(['ros2','run','pinchy_grabber','grabber_server','--ros-args','-p','hardware:=false','-p','require_arm_ready:=true','-p','config_file:='+str(ROOT/'src/pinchy_grabber/config/mock_demo.json')],env=cls.env,stdout=cls.log,stderr=subprocess.STDOUT,start_new_session=True)
        cls.context=Context();rclpy.init(context=cls.context,domain_id=214);cls.node=rclpy.create_node('grabber_test',context=cls.context)
        cls.executor=SingleThreadedExecutor(context=cls.context);cls.executor.add_node(cls.node)
        cls.state={};qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.node.create_subscription(String,'/pinchy_grabber/status',lambda m:setattr(cls,'state',json.loads(m.data)),qos)
        cls.safety=cls.node.create_publisher(String,SAFETY_STATUS,qos);cls.controller=cls.node.create_publisher(JointTrajectoryControllerState,CONTROLLER_STATE,10)
        cls.node.create_timer(.05,lambda:cls.controller.publish(JointTrajectoryControllerState()))
        cls.client=cls.node.create_client(GrabberCommand,'/pinchy_grabber/command')
        deadline=time.monotonic()+12
        while not cls.state and time.monotonic()<deadline:cls.executor.spin_once(timeout_sec=.1)
        if not cls.state:raise RuntimeError('Mock grabber failed to start: '+str(cls.folder))
    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown();cls.node.destroy_node();cls.context.shutdown();os.killpg(cls.process.pid,signal.SIGINT)
        try:cls.process.wait(timeout=8)
        except subprocess.TimeoutExpired:os.killpg(cls.process.pid,signal.SIGKILL);cls.process.wait(timeout=5)
        cls.log.close()
    def pump(self,seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:self.executor.spin_once(timeout_sec=.03)
    def command(self,name,pulse=0,confirmed=False):
        future=self.client.call_async(GrabberCommand.Request(command=name,pulse_us=pulse,hardware_confirmed=confirmed));deadline=time.monotonic()+4
        while not future.done() and time.monotonic()<deadline:self.executor.spin_once(timeout_sec=.03)
        self.assertTrue(future.done());return future.result()
    def test_01_no_startup_output_and_safety_inhibit_retains_pulses(self):
        self.assertFalse(self.state['pwm_enabled']);self.assertFalse(self.command('grab').success)
        self.safety.publish(String(data='READY'));self.pump(.3);self.assertTrue(self.command('grab').success)
        self.pump(.1);self.assertTrue(self.state['grab_pending']);self.assertTrue(self.state['pwm_enabled'])
        self.assertFalse(self.command('grab').success)
        self.safety.publish(String(data='HOLD: simulated fault'));self.pump(.2)
        self.assertFalse(self.command('release').success);self.assertTrue(self.command('hold').success)
        self.assertFalse(self.command('pulse',1500,True).success)
        self.pump(1.)
        self.assertEqual(self.state['pulse_us'],1400);self.assertFalse(self.state['pwm_enabled'])
        self.assertEqual(self.state['state'],'grab_pwm_off');self.assertFalse(self.state['grab_pending'])
    def test_02_one_shot_client_exit_does_not_stop_server_pwm(self):
        self.safety.publish(String(data='READY'));self.pump(.3)
        # The test's interlock timer continues while the child client waits.
        client=subprocess.Popen(['ros2','run','pinchy_grabber','grabber','release'],env=self.env,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        deadline=time.monotonic()+8
        while client.poll() is None and time.monotonic()<deadline:self.pump(.03)
        out,err=client.communicate(timeout=2);self.assertEqual(client.returncode,0,err);self.assertTrue(json.loads(out)['success'])
        self.pump(1.);self.assertEqual(self.state['pulse_us'],1600);self.assertTrue(self.state['pwm_enabled'])
        self.assertTrue(self.command('disable').success);self.pump(.3);self.assertFalse(self.state['pwm_enabled'])
        (self.folder/'result.json').write_text(json.dumps(dict(success=True,mock_only=True,physical_pwm_exported=False,final=self.state),indent=2)+'\n')

    def test_03_grab_timer_survives_one_shot_client_exit(self):
        self.safety.publish(String(data='READY'));self.pump(.3)
        process=subprocess.Popen(['ros2','run','pinchy_grabber','grabber','grab'],env=self.env,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        deadline=time.monotonic()+8;seen_on=False
        while process.poll() is None and time.monotonic()<deadline:
            self.pump(.02);seen_on=seen_on or self.state.get('grab_pending',False)
        out,err=process.communicate(timeout=2);self.assertEqual(process.returncode,0,err)
        self.assertTrue(json.loads(out)['success']);self.assertTrue(seen_on)
        self.pump(1.3);self.assertFalse(self.state['pwm_enabled']);self.assertEqual(self.state['pulse_us'],1400)
        self.assertEqual(self.state['state'],'grab_pwm_off')

    def test_04_both_testing_windows_use_shared_timed_grab_and_release(self):
        import importlib.util
        from python_qt_binding.QtWidgets import QApplication
        from pinchy_motion.panel import PosePanel
        spec=importlib.util.spec_from_file_location('commissioning_joint_sliders',ROOT/'src/pinchy_bringup/scripts/joint_sliders.py')
        sliders=importlib.util.module_from_spec(spec);spec.loader.exec_module(sliders)
        app=QApplication.instance() or QApplication([])
        self.safety.publish(String(data='READY'));self.pump(.3)
        for kind in ('joint','cartesian'):
            node=rclpy.create_node('testing_grabber_'+kind,context=self.context)
            window=sliders.Sliders(node,False) if kind=='joint' else PosePanel(node)
            controls=window.grabber_controls
            def until(predicate,seconds=4):
                deadline=time.monotonic()+seconds
                while not predicate() and time.monotonic()<deadline:app.processEvents();self.pump(.01)
                self.assertTrue(predicate(),controls.label.text())
            try:
                until(lambda:controls.grab_button.isEnabled())
                controls.grab_button.click();until(lambda:controls.status.get('grab_pending'))
                self.assertFalse(controls.grab_button.isEnabled())
                until(lambda:controls.status.get('state')=='grab_pwm_off')
                self.assertFalse(controls.status['pwm_enabled']);self.assertEqual(controls.status['pulse_us'],1400)
                controls.release_button.click();until(lambda:controls.status.get('state')=='release')
                self.assertTrue(controls.status['pwm_enabled']);self.assertEqual(controls.status['pulse_us'],1600)
                controls.hardware=True;controls.refresh();self.assertFalse(controls.grab_button.isEnabled());self.assertFalse(controls.release_button.isEnabled())
                controls.hardware=False;controls.status_at=0;controls.refresh();self.assertFalse(controls.grab_button.isEnabled())
            finally:
                window.timer.stop()
                if kind=='cartesian':window.target_timer.stop();window.queue_timer.stop()
                window.executor.shutdown();window.close();app.processEvents();node.destroy_node()
        self.assertTrue(self.command('disable').success)

    def test_05_guided_startup_rejects_duplicate_grabber_before_motor_startup(self):
        result=subprocess.run(['ros2','run','pinchy_bringup','startup_ready.py','--assert-idle','--assert-grabber-idle'],env=self.env,capture_output=True,text=True,timeout=10)
        self.assertNotEqual(result.returncode,0)
        self.assertIn('already has a grabber server',result.stdout)


if __name__=='__main__':unittest.main()
