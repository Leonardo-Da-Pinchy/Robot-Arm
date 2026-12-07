#!/usr/bin/python3
"""Live mock ADC node, fresh samples, motion-context logging and stale handling."""
import json,tempfile,time,unittest
from pathlib import Path
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import Float64,String
from pinchy_force.node import ForceNode

class MonitorTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.context=Context();rclpy.init(context=self.context,domain_id=206)
        self.monitor=ForceNode(context=self.context,parameter_overrides=[Parameter('log_directory',value=self.tmp.name)])
        self.node=rclpy.create_node('force_observer',context=self.context);self.executor=SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.monitor);self.executor.add_node(self.node);self.samples=[]
        self.node.create_subscription(String,'/pinchy_force/status',lambda m:self.samples.append(json.loads(m.data)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.voltage=self.node.create_publisher(Float64,'/pinchy_force/mock_voltage',10);self.motion=self.node.create_publisher(String,'/pinchy_motion/status',10)
        self.pump(.6)
    def tearDown(self):
        self.monitor.close();self.executor.shutdown();self.monitor.destroy_node();self.node.destroy_node();self.context.shutdown();self.tmp.cleanup()
    def pump(self,seconds):
        until=time.monotonic()+seconds
        while time.monotonic()<until:self.executor.spin_once(timeout_sec=.005)
    def test_response_recovery_unique_sample_logging_and_context(self):
        self.assertTrue(self.samples[-1]['valid']);self.assertEqual(self.samples[-1]['state'],'no_contact')
        self.motion.publish(String(data=json.dumps(dict(active=True,job=dict(job_id='run-test',step_name='stroke-1'),current_pose_xyz_rpy_deg=[.3,0,.2,0,0,0]))));self.pump(.1)
        self.voltage.publish(Float64(data=2.8));self.pump(.5);self.assertEqual(self.samples[-1]['state'],'in_band');self.assertFalse(self.samples[-1]['hardware'])
        self.voltage.publish(Float64(data=1.99));self.pump(.08);self.assertEqual(self.samples[-1]['state'],'overload')
        self.voltage.publish(Float64(data=3.43));self.pump(.6);self.assertEqual(self.samples[-1]['state'],'no_contact')
        self.monitor.close();rows=[json.loads(x) for x in self.monitor.log_path.read_text().splitlines()]
        seq=[r['sequence'] for r in rows];self.assertEqual(len(seq),len(set(seq)));self.assertGreater(len(rows),50)
        self.assertTrue(any(r.get('motion',{}).get('job',{}).get('job_id')=='run-test' for r in rows));self.assertTrue(all(r.get('correction_advisory',{}).get('applied') is False for r in rows))
    def test_dead_acquisition_cannot_look_fresh(self):
        self.monitor.stop_event.set();self.monitor.worker.join(1.);self.pump(.3)
        self.assertFalse(self.samples[-1]['valid']);self.assertEqual(self.samples[-1]['recommendation'],'stop')
    def test_bad_voltage_is_not_zero_force(self):
        self.voltage.publish(Float64(data=0.));self.pump(.15)
        self.assertFalse(self.samples[-1]['valid']);self.assertIsNone(self.samples[-1]['force_n'])

if __name__=='__main__':unittest.main()
