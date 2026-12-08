#!/usr/bin/python3
"""Ordered strokes/grip/wait and pressure supervision on a full mock ROS stack."""
import copy,json,os,subprocess,time,unittest,re,signal
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String,Float64
from std_srvs.srv import Trigger
from test_jobs_system import JobSystem
from test_cartesian import ROOT

class OrderedSystem(JobSystem):
    @classmethod
    def setUpClass(cls):
        super().setUpClass();env=dict(os.environ,ROS_DOMAIN_ID=str(cls.domain),ROS_LOG_DIR=str(cls.folder/'ros_logs'))
        log=(cls.folder/'grabber.log').open('w');cls.logs.append(log)
        cls.processes.append(subprocess.Popen(['ros2','run','pinchy_grabber','grabber_server','--ros-args','-p','hardware:=false','-p','config_file:='+str(ROOT/'calibration/grabber.json')],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        cls.grip={};cls.node.create_subscription(String,'/pinchy_grabber/status',lambda m:setattr(cls,'grip',json.loads(m.data)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        cls.voltage=cls.node.create_publisher(Float64,'/pinchy_force/mock_voltage',10)
        until=time.monotonic()+10
        while (not cls.grip or not cls.status.get('force_sensor',{}).get('valid')) and time.monotonic()<until:cls.executor.spin_once(timeout_sec=.1)
        if not cls.grip or not cls.status.get('force_sensor',{}).get('valid'):raise RuntimeError('Mock grabber/force monitor unavailable')
        # Our own subscription can discover the newly started server before the
        # gateway's client/subscription. Allow DDS discovery before the first job;
        # production's fresh matching-server requirement remains unchanged.
        discovery_until=time.monotonic()+2.
        while time.monotonic()<discovery_until:cls.executor.spin_once(timeout_sec=.05)
    def test_05_ordered_actions_surround_one_continuous_stroke(self):
        d=self.data();d['schema_version']=2;stroke=d['steps'][0]
        d['steps']=[dict(step_id='open',kind='release'),stroke,dict(step_id='grip',kind='grab'),dict(step_id='settle',kind='wait',duration_s=.3)]
        plan=self.preview(d);self.assertTrue(plan.success,plan.message);result=self.execute(plan);self.assertTrue(result.result.success,result.result.message)
        self.pump(.4);self.assertEqual(self.grip['last_command'],'grab');self.assertEqual(self.grip['pulse_us'],1800);self.assertFalse(self.grip['pwm_enabled'])
        text=(self.folder/'launch-0.log').read_text();events=[]
        for line in text.splitlines():
            if 'JOB_EVENT ' in line:
                try:row=json.loads(line.split('JOB_EVENT ',1)[1])
                except ValueError:continue
                if row.get('job_id')==d['job_id'] and row.get('event')=='operation_started':events.append(row['kind'])
        self.assertEqual(events[-4:],['grabber','motion','grabber','wait'])
    def test_06_stop_during_wait_never_sends_next_grip(self):
        before=self.grip['last_command'];d=dict(schema_version=2,job_id='cancel-wait',steps=[dict(step_id='wait',kind='wait',duration_s=2.),dict(step_id='close',kind='grab')])
        plan=self.preview(d);self.assertTrue(plan.success,plan.message);handle=self.execute(plan,wait=False);self.pump(.3)
        self.assertTrue(self.wait(handle.cancel_goal_async(),5).goals_canceling);result=self.wait(handle.get_result_async(),15);self.assertFalse(result.result.success)
        self.pump(.4);self.assertEqual(self.grip['last_command'],before)
    def test_07_overload_aborts_before_later_gripper_action(self):
        self.voltage.publish(Float64(data=3.43));self.pump(.5);d=self.data();d['steps']=d['steps'][:1]+[dict(step_id='do-not-grip',kind='release')];d['steps'][0]['pressure']='supervise'
        before=self.grip['last_command'];plan=self.preview(d);self.assertTrue(plan.success,plan.message);handle=self.execute(plan,wait=False);self.pump(.3)
        self.voltage.publish(Float64(data=1.99));result=self.wait(handle.get_result_async(),15);self.assertFalse(result.result.success);self.assertIn('overload',result.result.message.lower())
        self.pump(.4);self.assertEqual(self.grip['last_command'],before);self.voltage.publish(Float64(data=3.43));self.pump(.5)

    def test_08_sensor_process_loss_holds_and_discards_later_release(self):
        self.voltage.publish(Float64(data=3.43));self.pump(.5);d=self.data();d['steps']=d['steps'][:1]+[dict(step_id='no-release-after-dropout',kind='release')];d['steps'][0]['pressure']='supervise'
        before=self.grip['last_command'];plan=self.preview(d);self.assertTrue(plan.success,plan.message);handle=self.execute(plan,wait=False);self.pump(.3)
        match=re.search(r'\[force_sensor-\d+\]: process started with pid \[(\d+)\]',(self.folder/'launch-0.log').read_text())
        self.assertIsNotNone(match);os.kill(int(match.group(1)),signal.SIGINT)
        result=self.wait(handle.get_result_async(),15);self.assertFalse(result.result.success);self.assertIn('force sensor',result.result.message.lower())
        self.pump(.4);self.assertEqual(self.grip['last_command'],before)


def load_tests(loader,tests,pattern):return unittest.TestSuite(OrderedSystem(n) for n in ['test_05_ordered_actions_surround_one_continuous_stroke','test_06_stop_during_wait_never_sends_next_grip','test_07_overload_aborts_before_later_gripper_action','test_08_sensor_process_loss_holds_and_discards_later_release'])
if __name__=='__main__':unittest.main()
