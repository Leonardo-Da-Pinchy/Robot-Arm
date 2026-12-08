#!/usr/bin/python3
"""Attended pickup through live ROS/MoveIt/JTC, simulated motor/ADC/PWM only."""
import json,os,tempfile,time,unittest,xml.etree.ElementTree as ET
from std_msgs.msg import Float64,String
from rclpy.qos import QoSProfile,DurabilityPolicy
from pinchy_motion import rack_teaching as rt
from test_ordered_job_system import OrderedSystem
from pinchy_motion.pickup import normalize_pickup,poses
from pinchy_motion.pen_handling import sequence
from pinchy_motion.pickup_transit import ROOT
from pinchy_motion.ik import BoundedIK
from pinchy_bringup.control_contract import JOINTS,model_limits
from table_limit_compatibility import calibrated

class EmptyPickupSystem(OrderedSystem):
    @classmethod
    def setUpClass(cls):
        cls.teaching_temp=tempfile.TemporaryDirectory();cls.teaching_path=ROOT/cls.teaching_temp.name/'rack.json'
        cls.prior_env=os.environ.get('PINCHY_RACK_TEACHING_CONFIG');cls.prior_path=rt.PATH
        os.environ['PINCHY_RACK_TEACHING_CONFIG']=str(cls.teaching_path);rt.PATH=cls.teaching_path
        super().setUpClass()
        models=[];sub=cls.node.create_subscription(String,'/robot_description',lambda m:models.append(m.data),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        until=time.monotonic()+8
        while not models and time.monotonic()<until:cls.executor.spin_once(timeout_sec=.05)
        cls.node.destroy_subscription(sub)
        if not models:raise RuntimeError('No mock model')
        cls.live_model=models[-1]
        captures=json.loads((ROOT/'calibration/rack_teaching.json').read_text())
        # Mock control has no physical encoder zero params. Re-sign ONLY this
        # temporary synthetic test copy, never the owner's actual calibration.
        for record in captures['holders'].values():record['model_signature']=rt.signature(ET.fromstring(cls.live_model))
        cls.teaching_path.write_text(json.dumps(captures))
    @classmethod
    def tearDownClass(cls):
        try:super().tearDownClass()
        finally:
            rt.PATH=cls.prior_path;cls.teaching_temp.cleanup()
            if cls.prior_env is None:os.environ.pop('PINCHY_RACK_TEACHING_CONFIG',None)
            else:os.environ['PINCHY_RACK_TEACHING_CONFIG']=cls.prior_env

    def test_attended_empty_insert_sensor_stop_loaded_extract(self):
        model=self.live_model;root=ET.fromstring(model);solver=BoundedIK(root,model_limits(root))
        settings=normalize_pickup(dict(holder='pen_hole_1',use_staging=True,require_contact=True,calibration_cycles=1,post_grip_check=False))
        d=dict(session_id='payload-flow',index=0,action='pickup',declared_held=0,target_holder='pen_hole_1',drop_height_m=.03,settings=settings)
        top,bottom=poses(root,settings);contact_z=bottom[2,3]+.002;enabled=[False]
        def voltage():
            height=solver.evaluate([self.state[n] for n in JOINTS])[0][2,3]
            self.voltage.publish(Float64(data=3.10 if enabled[0] and height<contact_z else 3.43))
        timer=self.node.create_timer(.02,voltage);events=[]
        try:
            for i,row in enumerate(sequence(d)):
                if row['kind']=='touch':enabled[0]=True
                document=dict(schema_version=2,job_id='payload-flow-'+str(i),steps=[dict(step_id='phase-'+str(i),kind='pen_handling',handling=dict(d,index=i))])
                started=time.monotonic();plan=self.preview(document);self.assertTrue(plan.success,f"{row['kind']}: {plan.message}");self.assertTrue(plan.plan_id,plan.message)
                planned_s=time.monotonic()-started
                expected='vertical_extract' if row['kind']=='extract' else 'loaded' if row['kind'] in ('confirm_pickup','stage') else 'empty'
                self.assertIn('Collision tool: '+expected,plan.message)
                result=self.execute(plan);self.assertTrue(result.result.success,result.result.message);self.pump(.35)
                if row['kind']=='extract':enabled[0]=False
                events.append(dict(kind=row['kind'],planning_s=planned_s,result=result.result.message))
            self.assertEqual(self.status['pen_handling']['inventory']['held'],1)
            self.assertFalse(self.grip['pwm_enabled']);self.assertEqual(self.grip['last_command'],'grab')
            self.assertEqual(len(self.status['pen_handling']['session']['contacts']),1)
            # Return uses the held slot's cached pickup approach, independent
            # of a different next-pickup target or legacy drop-height setting.
            returned=dict(d,session_id='cached-return-flow',action='return',declared_held=1,target_holder='pen_hole_3',drop_height_m=.01)
            for i,row in enumerate(sequence(returned)):
                doc=dict(schema_version=2,job_id='cached-return-'+str(i),steps=[dict(step_id='return-'+str(i),kind='pen_handling',handling=dict(returned,index=i))])
                plan=self.preview(doc);self.assertTrue(plan.success,f"return {row['kind']}: {plan.message}")
                if row['kind']=='return_hover':self.assertIn('cached joint pose (no IK)',plan.message)
                result=self.execute(plan);self.assertTrue(result.result.success,result.result.message);self.pump(.35)
                if row['kind']=='return_hover':
                    import numpy as np
                    np.testing.assert_allclose(self.status['current_pose_xyz_rpy_deg'][:3],top[:3,3],atol=.002)
                events.append(dict(kind='return_'+row['kind'],result=result.result.message))
            self.assertEqual(self.status['pen_handling']['inventory']['held'],0)
            (ROOT/'docs/validation/pickup_payload_2026_12_07/attended_system.json').write_text(json.dumps(dict(physical_motion=False,sensor='synthetic deep contact 2 mm above maximum insertion',events=events),indent=2)+'\n')
        finally:self.node.destroy_timer(timer);self.voltage.publish(Float64(data=3.43))

def load_tests(loader,tests,pattern):return unittest.TestSuite([EmptyPickupSystem('test_attended_empty_insert_sensor_stop_loaded_extract')])
if __name__=='__main__':unittest.main()
