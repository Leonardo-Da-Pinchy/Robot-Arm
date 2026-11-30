#!/usr/bin/python3
"""Installed launch/window/grabber integration, mock only; no physical PWM."""
import json,os,signal,subprocess,tempfile,time,unittest
from pathlib import Path
os.environ['QT_QPA_PLATFORM']='offscreen'
import rclpy
from rclpy.context import Context
from python_qt_binding.QtWidgets import QApplication
from ament_index_python.packages import get_package_share_directory
from pinchy_jobs.panel import JobPanel
ROOT=Path(__file__).resolve().parents[1]


class JobLaunchTest(unittest.TestCase):
    def test_installed_examples_and_mock_grabber_work_through_product_launch(self):
        folder=Path(tempfile.mkdtemp(prefix='job-launch-smoke-'));print('Artifacts:',folder,flush=True)
        env=dict(os.environ,ROS_DOMAIN_ID='219',ROS_LOG_DIR=str(folder/'ros_logs'))
        log=(folder/'launch.log').open('w')
        proc=subprocess.Popen(['ros2','launch','pinchy_jobs','mock_jobs.launch.py','rviz:=false','job_panel:=false',f'calibration:={ROOT / "calibration/arm.json"}'],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        context=Context();rclpy.init(context=context,domain_id=219);node=rclpy.create_node('job_launch_smoke',context=context)
        app=QApplication.instance() or QApplication([]);window=JobPanel(node)
        def until(predicate,seconds):
            deadline=time.monotonic()+seconds
            while not predicate() and time.monotonic()<deadline:app.processEvents();time.sleep(.02)
            self.assertTrue(predicate(),window.notice.text())
        try:
            path=Path(get_package_share_directory('pinchy_jobs'))/'examples/02_measured_cylinder_circle.json'
            window.load_path(path);self.assertEqual(window.steps.count(),1,window.notice.text())
            until(lambda:window.status.get('ready') and window.grab_button.isEnabled(),35)
            self.assertFalse(window.grabber_status['pwm_enabled'])
            nodes=[name for name,_ in node.get_node_names_and_namespaces()]
            self.assertEqual(nodes.count('pinchy_grabber'),1,nodes)
            self.assertEqual(nodes.count('pinchy_motion'),1,nodes)
            self.assertEqual(nodes.count('controller_manager'),1,nodes)
            window.command_grabber('grab');until(lambda:window.grabber_status.get('pulse_us')==1400 and window.grabber_status.get('grab_pending'),5)
            self.assertFalse(window.grab_button.isEnabled())
            until(lambda:window.grabber_status.get('state')=='grab_pwm_off' and not window.grabber_status.get('pwm_enabled'),3)
            self.assertEqual(window.grabber_status['pulse_us'],1400)
            self.assertIn('grip command complete; PWM off',window.grabber_info.text())
            window.command_grabber('release');until(lambda:window.grabber_status.get('pulse_us')==1600,5)
            cylinder_steps=window.steps.count()
            window.load_path(Path(get_package_share_directory('pinchy_jobs'))/'examples/01_two_air_strokes.json')
            before=list(window.status['current_pose_xyz_rpy_deg']);window.plan()
            until(lambda:not window.busy,300);self.assertTrue(window.plan_id,window.notice.text())
            for first,last in zip(before[:3],window.status['current_pose_xyz_rpy_deg'][:3]):self.assertAlmostEqual(first,last,delta=.0002)
            window.execute();until(lambda:not window.executing,90)
            self.assertIn('Controller completed',window.notice.text())
            report=dict(success=True,physical_motors_moved=False,hardware_pwm_enabled=False,wrapper_launch_ready=True,installed_cylinder_steps=cylinder_steps,mock_grab_release_via_window=True,
                complete_air_job_steps=4,complete_job_executed=True,completion=window.notice.text())
            (folder/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        finally:
            window.busy=window.executing=False;window.timer.stop();window.executor.shutdown();window.close();node.destroy_node();context.shutdown()
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=15)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
            log.close()


if __name__=='__main__':unittest.main()
