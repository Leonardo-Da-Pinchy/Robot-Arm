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
from test_force_calibration_runtime import curve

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
        self.motion.publish(String(data=json.dumps(dict(active=True,job=dict(job_id='run-test',step_name='stroke-1'),current_pose_xyz_rpy_deg=[.3,0,.2,0,0,0],automatic_force_correction=True,force_control=dict(phase='regulating',normal_offset=-.0004)))));self.pump(.1)
        self.voltage.publish(Float64(data=2.8));self.pump(.5);self.assertEqual(self.samples[-1]['state'],'in_band');self.assertFalse(self.samples[-1]['hardware'])
        self.voltage.publish(Float64(data=1.99));self.pump(.08);self.assertEqual(self.samples[-1]['state'],'overload')
        self.voltage.publish(Float64(data=3.43));self.pump(.6);self.assertEqual(self.samples[-1]['state'],'no_contact')
        self.monitor.close();rows=[json.loads(x) for x in self.monitor.log_path.read_text().splitlines()]
        seq=[r['sequence'] for r in rows];self.assertEqual(len(seq),len(set(seq)));self.assertGreater(len(rows),50)
        self.assertTrue(any(r.get('motion',{}).get('job',{}).get('job_id')=='run-test' for r in rows));self.assertTrue(all(r.get('correction_advisory',{}).get('applied') is False for r in rows))
        self.assertTrue(any(r.get('motion',{}).get('force_control',{}).get('normal_offset')==-.0004 for r in rows))
    def test_dead_acquisition_cannot_look_fresh(self):
        self.monitor.stop_event.set();self.monitor.worker.join(1.);self.pump(.3)
        self.assertFalse(self.samples[-1]['valid']);self.assertEqual(self.samples[-1]['recommendation'],'stop')
    def test_bad_voltage_is_not_zero_force(self):
        self.voltage.publish(Float64(data=0.));self.pump(.15)
        self.assertFalse(self.samples[-1]['valid']);self.assertIsNone(self.samples[-1]['force_n'])

class CalibratedMonitorTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.folder=Path(self.tmp.name)
        (self.folder/'curve.json').write_text(json.dumps(curve()))
        (self.folder/'force_sensor.json').write_text(json.dumps(dict(schema_version=1,calibration_file='curve.json',
            assembly_id='test-holder',excitation_v=3.3,resistor_ohm=10000.,
            force_limits_n=dict(contact=.1,target_min=.4,target_max=.6,overload=1.))))
        self.context=Context();rclpy.init(context=self.context,domain_id=207)
        self.monitor=ForceNode(context=self.context,parameter_overrides=[
            Parameter('log_directory',value=str(self.folder/'logs')),
            Parameter('calibration_config',value=str(self.folder/'force_sensor.json'))])
        self.monitor.mock_voltage=2.8
        self.node=rclpy.create_node('calibrated_force_observer',context=self.context)
        self.executor=SingleThreadedExecutor(context=self.context);self.executor.add_node(self.monitor);self.executor.add_node(self.node)
        self.samples=[]
        self.node.create_subscription(String,'/pinchy_force/status',lambda m:self.samples.append(json.loads(m.data)),
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pump(.6)

    def tearDown(self):
        self.monitor.close();self.executor.shutdown();self.monitor.destroy_node();self.node.destroy_node();self.context.shutdown();self.tmp.cleanup()

    def pump(self,seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:self.executor.spin_once(timeout_sec=.005)

    def test_calibrated_publish_raw_overload_and_disk_record(self):
        row=self.samples[-1];self.assertTrue(row['valid']);self.assertAlmostEqual(row['force_n'],.5,places=3)
        self.assertEqual(row['force_band_state'],'in_band');self.assertFalse(row['hardware_qualified'])
        self.monitor.mock_voltage=2.2;self.pump(.08)
        self.assertEqual(self.samples[-1]['state'],'overload')
        self.monitor.close()
        rows=[json.loads(line) for line in self.monitor.log_path.read_text().splitlines()]
        self.assertTrue(any(r['force_calibrated'] and abs(r['force_n']-.5)<.01 for r in rows))
        self.assertTrue(all(r['calibration_id']==row['calibration_id'] for r in rows))

    def test_capture_subscriber_uses_same_monitor_without_i2c_or_arm_clients(self):
        from pinchy_force.calibration import CaptureWindow
        from pinchy_force.feedback import fresh_sample
        window=CaptureWindow(False,count=10)
        self.samples.clear()
        self.pump(.3)
        for row in self.samples:
            # Replay arrival times conservatively from each published source stamp.
            received=row['sample_monotonic']+row['age_s']
            if window.add(fresh_sample(row,received,False,received)):break
        point=window.point(.5)
        self.assertAlmostEqual(point['voltage_v'],2.8,places=3)
        self.assertEqual(point['samples'],10)
        self.assertEqual(point['session_id'],self.monitor.session)

    def test_capture_cli_receives_live_mock_samples(self):
        import os,subprocess
        destination=self.folder/'capture.json'
        command=['/usr/bin/python3',str(Path(__file__).resolve().parent/'force_calibrate.py'),'capture',
            '--calibration',str(destination),'--assembly-id','test-holder','--excitation','3.3',
            '--resistor','10000','--force-newtons','.5','--samples','10','--timeout','8']
        process=subprocess.Popen(command,env=dict(os.environ,ROS_DOMAIN_ID='207'),stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        try:
            deadline=time.monotonic()+12
            while process.poll() is None and time.monotonic()<deadline:self.pump(.05)
            if process.poll() is None:process.kill()
            output,error=process.communicate(timeout=2)
            self.assertEqual(process.returncode,0,error)
            self.assertAlmostEqual(json.loads(output)['capture']['voltage_v'],2.8,places=3)
            self.assertTrue(json.loads(destination.read_text())['mock_only'])
        finally:
            if process.poll() is None:process.kill();process.wait()


if __name__=='__main__':unittest.main()
