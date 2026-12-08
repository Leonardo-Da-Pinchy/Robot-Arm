#!/usr/bin/python3
"""Replay terminal teaching with synthetic ROS feedback; no motor services exist."""
import json,os,select,subprocess,tempfile,threading,time,unittest,xml.etree.ElementTree as ET
from pathlib import Path
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String,Header
from sensor_msgs.msg import JointState
from pinchy_bringup.control_contract import JOINTS
from pinchy_motion.pickup_transit import ROOT,defaults
from pinchy_motion.rack_teaching import read,review

class TerminalTeachingSystem(unittest.TestCase):
    def test_complete_interactive_capture_and_activation(self):self.exercise(False)
    def test_five_points_recapture_and_top_plus_twenty_mm(self):self.exercise(True)
    def exercise(self,pen_tops):
        with tempfile.TemporaryDirectory() as folder:
            destination=Path(folder)/'rack.json';context=Context();rclpy.init(context=context,domain_id=226);node=rclpy.create_node('synthetic_rack_feedback',context=context)
            qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL);model=node.create_publisher(String,'/robot_description',qos);state=node.create_publisher(JointState,'/joint_states',10);status=node.create_publisher(String,'/pinchy_motion/status',qos)
            text=(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text();profile=defaults()['rack_joint_poses']['pen_hole_3/approach']['insertion_corridor'];indices=[round(i*(len(profile['positions'])-1)/(4 if pen_tops else 2)) for i in range(5 if pen_tops else 3)];which=[0]
            def publish():
                model.publish(String(data=text));q=profile['positions'][indices[which[0]]];state.publish(JointState(header=Header(stamp=node.get_clock().now().to_msg()),name=list(JOINTS),position=q));status.publish(String(data=json.dumps(dict(active=False,safety='FREE_DRIVE',job=None,force_sensor=dict(valid=True,age_s=0,voltage_v=3.15 if which[0]==len(indices)-1 else 3.43,contact=which[0]==len(indices)-1,hardware=False)))))
            timer=node.create_timer(.025,publish);executor=SingleThreadedExecutor(context=context);executor.add_node(node);thread=threading.Thread(target=executor.spin,daemon=True);thread.start();process=None;captured=bytearray()
            try:
                process=subprocess.Popen(['ros2','run','pinchy_motion','pickup_teach','--holder','3','--file',str(destination)]+(['--pen-tops'] if pen_tops else []),env=dict(os.environ,ROS_DOMAIN_ID='226'),stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
                def until(pattern):
                    buf=bytearray();deadline=time.monotonic()+15
                    while pattern not in buf and time.monotonic()<deadline:
                        if select.select([process.stdout],[],[],.2)[0]:
                            chunk=os.read(process.stdout.fileno(),8192)
                            if not chunk:break
                            captured.extend(chunk);buf.extend(chunk)
                    self.assertIn(pattern,buf,bytes(captured).decode(errors='replace'))
                def answer(value):process.stdin.write(value+b'\n');process.stdin.flush()
                for i in range(len(indices)):
                    until(b'q cancels: ' if pen_tops else b'q cancels): ');which[0]=i;time.sleep(1.3);answer(b'')
                if pen_tops:
                    until(b'Point number 1');answer(b'3');until(b'q cancels: ');which[0]=2;time.sleep(1.3);answer(b'');until(b'Point number 1');answer(b'')
                until(b'Save these five snapshots and replace this holder? [y/N]: ' if pen_tops else b'Save these three snapshots? [y/N]: ');answer(b'y');until(b'Use this taught line');answer(b'y')
                tail,_=process.communicate(timeout=15);captured.extend(tail);self.assertEqual(process.returncode,0,captured.decode(errors='replace'))
                record=read(destination)['holders']['pen_hole_3'];self.assertTrue(record['active']);self.assertFalse(record['hardware_qualified']);self.assertTrue(review(ET.fromstring(text),record)['planning_usable']);self.assertEqual(len(record['snapshots']),3);self.assertAlmostEqual(record['snapshots']['bottom']['pressure']['voltage_v'],3.15)
                if pen_tops:
                    self.assertEqual(len(record['alignment_samples']),5);self.assertEqual(record['planning_mode'],'top_vertical');self.assertEqual(record['approach_above_m'],.020);self.assertEqual(record['world_xy_offset_m'],[0.,0.]);self.assertTrue(record['alignment_review']['model_consistent'])
                print('Synthetic terminal capture passed; saved top/middle/bottom, contact sample and activation without a control server.',flush=True)
            finally:
                if process and process.poll() is None:process.terminate();process.wait(timeout=5)
                executor.shutdown();thread.join(timeout=2);node.destroy_node();context.shutdown()
if __name__=='__main__':unittest.main()
