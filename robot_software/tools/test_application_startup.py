#!/usr/bin/python3
"""Shared motion/job launch contract tests; no hardware commands."""
import importlib.util,struct,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock,patch
from launch import LaunchContext
from start_arm import application_launch_command,check_application_requirements,ROOT


def planning():
    path=ROOT/'src/pinchy_moveit_config/launch/planning.launch.py'
    spec=importlib.util.spec_from_file_location('shared_application_planning',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);return module


class ApplicationStartupTests(unittest.TestCase):
    def args(self,**changes):
        return SimpleNamespace(**dict(dict(motion=True,jobs=False,no_gui=True,no_grabber=False,wizard_only=False,
            grabber_calibration=ROOT/'calibration/grabber.json'),**changes))
    def test_motion_and_jobs_enable_same_shared_grabber_settings(self):
        motion=application_launch_command(self.args());jobs=application_launch_command(self.args(motion=False,jobs=True))
        self.assertEqual(motion[2:4],('pinchy_moveit_config','planning.launch.py'))
        self.assertEqual(jobs[2:4],('pinchy_jobs','jobs.launch.py'))
        for command in (motion,jobs):
            self.assertIn('force_sensor:=true',command);self.assertIn('grabber:=true',command);self.assertIn('grabber_pinmux_confirmed:=true',command)
            self.assertIn('grabber_adopt_existing:=true',command)
            self.assertIn('hardware:=true',command);self.assertIn('rviz:=false',command)
            self.assertIn('grabber_config:='+str((ROOT/'calibration/grabber.json').resolve()),command)
        self.assertIn('grabber:=false',application_launch_command(self.args(no_grabber=True)))
        self.assertIn('force_sensor:=false',application_launch_command(self.args(no_force_sensor=True)))
    def test_both_apps_accept_the_same_optional_platform_tracker(self):
        for jobs in [False,True]:
            args=self.args(jobs=jobs,motion=not jobs,platform_tracking=True,platform_layout=Path('/tmp/owner_platform.yaml'),camera_serial='camera-serial')
            command=application_launch_command(args)
            self.assertIn('platform_tracking:=true',command)
            self.assertIn('platform_layout:=/tmp/owner_platform.yaml',command)
            self.assertIn('camera_serial:=camera-serial',command)
            self.assertIn('camera_view:=false',command)
            self.assertIn('camera_view:=true',application_launch_command(self.args(jobs=jobs,motion=not jobs,platform_tracking=True,no_gui=False)))
        self.assertNotIn('platform_tracking:=true',application_launch_command(self.args()))

    def test_low_level_attach_opt_out_does_not_start_another_grabber(self):
        context=LaunchContext();context.launch_configurations['grabber']='false'
        self.assertEqual(planning().grabber_setup(context),[])
    def test_shared_mock_composition_uses_only_mock_profile_and_no_pinmux_confirmation(self):
        context=LaunchContext();context.launch_configurations.update(grabber='true',hardware='false',grabber_config='',grabber_pinmux_confirmed='false',grabber_adopt_existing='false')
        actions=planning().grabber_setup(context);self.assertEqual(len(actions),1)
        args=dict(actions[0].launch_arguments)
        self.assertTrue(str(args['config_file']).endswith('/config/mock_demo.json'))
        self.assertEqual(args['hardware'].perform(context),'false')
        self.assertEqual(args['pinmux_confirmed'].perform(context),'false')
        self.assertEqual(args['require_arm_ready'].perform(context),'false')
    def test_grabber_preflight_checks_configuration_before_any_motor_bus_is_opened(self):
        with patch('start_arm.ros_command',side_effect=lambda args,*command:list(command)),patch('start_arm.subprocess.run',return_value=SimpleNamespace(returncode=0)),patch('pinchy_grabber.control.Configuration.load',return_value=SimpleNamespace(mock_only=False)),patch('jetson_peripherals.live_pinmux',return_value={'verified':False}):
            with self.assertRaisesRegex(RuntimeError,'pin 33 SFIO'):check_application_requirements(self.args())
    def test_grabber_preflight_checks_the_servo_clock_parent(self):
        for clock,success in [(14,True),(243,False)]:
            with self.subTest(clock=clock),patch('start_arm.ros_command',side_effect=lambda args,*command:list(command)),patch('start_arm.subprocess.run',return_value=SimpleNamespace(returncode=0)),patch('pinchy_grabber.control.Configuration.load',return_value=SimpleNamespace(mock_only=False)),patch('jetson_peripherals.live_pinmux',return_value={'verified':True}),patch('pathlib.Path.read_bytes',return_value=struct.pack('>II',3,clock)):
                if success:check_application_requirements(self.args())
                else:
                    with self.assertRaisesRegex(RuntimeError,'19.2 MHz'):check_application_requirements(self.args())
    def test_mock_platform_tracking_never_opens_real_camera(self):
        for hardware,expected in [('false','synthetic'),('true','realsense')]:
            context=LaunchContext();context.launch_configurations.update(platform_tracking='true',hardware=hardware,platform_layout='layout.yaml',camera_serial='')
            actions=planning().perception_setup(context);self.assertEqual(len(actions),1)
            self.assertEqual(dict(actions[0].launch_arguments)['source'],expected)
        context=LaunchContext();context.launch_configurations['platform_tracking']='false'
        self.assertEqual(planning().perception_setup(context),[])

    def test_physical_application_rejects_mock_grabber_profile(self):
        with patch('start_arm.ros_command',side_effect=lambda args,*command:list(command)),patch('start_arm.subprocess.run',return_value=SimpleNamespace(returncode=0)),patch('pinchy_grabber.control.Configuration.load',return_value=SimpleNamespace(mock_only=True)):
            with self.assertRaisesRegex(ValueError,'mock-only'):check_application_requirements(self.args())

    def test_arm_only_startup_skips_physical_pinmux_checks(self):
        with patch('start_arm.ros_command',side_effect=lambda args,*command:list(command)),patch('start_arm.subprocess.run',return_value=SimpleNamespace(returncode=0)),patch('jetson_peripherals.live_pinmux') as pinmux:
            check_application_requirements(self.args(no_grabber=True));pinmux.assert_not_called()


if __name__=='__main__':unittest.main()
