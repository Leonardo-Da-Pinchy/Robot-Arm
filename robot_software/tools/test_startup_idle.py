#!/usr/bin/python3
"""Read-only graph preflight on an isolated ROS domain; never opens hardware."""
import os,subprocess,sys,unittest
from pathlib import Path
import rclpy
from rclpy.context import Context
from std_msgs.msg import String
from sensor_msgs.msg import JointState

SCRIPT=Path(__file__).resolve().parents[1]/'src/pinchy_bringup/scripts/startup_ready.py'

class IdleGraphTests(unittest.TestCase):
    def setUp(self):
        self.domain=218;self.context=Context();rclpy.init(context=self.context,domain_id=self.domain)
        self.node=rclpy.create_node('waiting_pickup_test',context=self.context)
    def tearDown(self):self.node.destroy_node();self.context.shutdown()
    def check(self,grabber=False):
        return subprocess.run([sys.executable,str(SCRIPT),'--assert-idle']+(['--assert-grabber-idle'] if grabber else []),env=dict(os.environ,ROS_DOMAIN_ID=str(self.domain)),capture_output=True,text=True,timeout=8)
    def test_subscribers_alone_do_not_block_startup(self):
        self.node.create_subscription(String,'/robot_description',lambda m:None,10)
        self.node.create_subscription(JointState,'/joint_states',lambda m:None,10)
        result=self.check();self.assertEqual(result.returncode,0,result.stdout+result.stderr)
    def test_actual_model_or_joint_publishers_block_startup(self):
        for kind,topic in [(String,'/robot_description'),(JointState,'/joint_states')]:
            with self.subTest(topic=topic):
                pub=self.node.create_publisher(kind,topic,10)
                result=self.check();self.assertEqual(result.returncode,1,result.stdout+result.stderr)
                self.assertIn('robot control/model publishers',result.stdout);self.node.destroy_publisher(pub)
    def test_controller_manager_node_still_blocks_without_topics(self):
        controller=rclpy.create_node('controller_manager',context=self.context)
        try:self.assertEqual(self.check().returncode,1)
        finally:controller.destroy_node()
    def test_grabber_guard_remains(self):
        grabber=rclpy.create_node('pinchy_grabber',context=self.context)
        try:
            result=self.check(True);self.assertEqual(result.returncode,1);self.assertIn('grabber server',result.stdout)
        finally:grabber.destroy_node()

if __name__=='__main__':unittest.main()
