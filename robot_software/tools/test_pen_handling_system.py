#!/usr/bin/python3
"""Real ROS/MoveIt/controllers, mock motors/ADC/PWM only: attended handling steps."""
import json,unittest,math,time
from test_ordered_job_system import OrderedSystem
from test_pen_handling import spec
from pinchy_motion.pen_handling import sequence
from pinchy_motion_interfaces.srv import GrabberCommand
from pinchy_motion_interfaces.action import ExecutePlan
from pinchy_bringup.control_contract import JOINTS

class HandlingSystem(OrderedSystem):
    def document(self,d,index):
        return dict(schema_version=2,job_id='attended-'+d['session_id'],steps=[dict(step_id='phase-'+str(index),kind='pen_handling',handling=dict(d,index=index))])
    def confirm(self,d):
        plan=self.preview(self.document(d,0));self.assertTrue(plan.success,plan.message);result=self.execute(plan);self.assertTrue(result.result.success,result.result.message);self.pump(.4)
    def test_01_lift_from_zero_without_planning_impossible_later_insertion(self):
        d=spec();d['session_id']='lift-from-zero';before=dict(self.state);self.confirm(d)
        for name in JOINTS:self.assertAlmostEqual(self.state[name],before[name],delta=.002)
        start=list(self.status['current_pose_xyz_rpy_deg']);plan=self.preview(self.document(d,1));self.assertTrue(plan.success,plan.message)
        self.assertEqual(json.loads(plan.steps_report_json)[0]['operation_count'],1)
        result=self.execute(plan);self.assertTrue(result.result.success,result.result.message);self.pump(.4)
        end=self.status['current_pose_xyz_rpy_deg']
        from pinchy_motion.pickup_transit import ROOT
        from pinchy_motion.pickup_transit import defaults
        for name,value in zip(JOINTS,defaults()['staging_joint_deg']):self.assertAlmostEqual(self.state[name],math.radians(value),delta=.002)
        self.assertEqual(self.status['pen_handling']['session']['index'],2)
    def test_02_return_marker_three_via_hover_release_and_manual_confirmation(self):
        d=spec('return',held=3,target=1);d['session_id']='return-three';events=[]
        for index,row in enumerate(sequence(d)):
            before=dict(self.state);began=time.monotonic();plan=self.preview(self.document(d,index));planning_s=time.monotonic()-began;self.assertTrue(plan.success,f"{index} {row['kind']}: {plan.message}")
            for name in JOINTS:self.assertAlmostEqual(self.state[name],before[name],delta=.002)
            result=self.execute(plan);self.assertTrue(result.result.success,f"{row['kind']}: {result.result.message}");self.pump(.35)
            observed=self.status['pen_handling'];self.assertEqual(observed['session']['index'],index+1)
            if row['kind']=='return_hover':
                current=self.status['current_pose_xyz_rpy_deg'];self.assertAlmostEqual(current[1],.2744,delta=.001);self.assertAlmostEqual(current[2],.0296+.03,delta=.001)
            if row['kind']=='drop':self.assertIsNone(observed['inventory']['held']);self.assertEqual(self.grip['last_command'],'release')
            if row['kind']=='confirm_drop':self.assertEqual(observed['inventory']['held'],0)
            events.append(dict(index=index,kind=row['kind'],planning_s=planning_s,motion_duration_s=plan.duration,inventory=observed['inventory'],message=result.result.message))
        self.assertAlmostEqual(self.state['wrist_roll'],0.,delta=.002);self.assertEqual(self.status['pen_handling']['inventory']['held'],0)
        (self.folder/'stepwise_return.json').write_text(json.dumps(dict(physical_motion=False,drop_height_m=.03,held_slot_used=3,ignored_target_slot=1,events=events),indent=2)+'\n')
    def test_03_out_of_order_step_and_external_same_command_invalidate_old_plans(self):
        d=spec('return',held=3);d['session_id']='order-and-inventory';self.confirm(d)
        plan=self.preview(self.document(d,1));self.assertTrue(plan.success,plan.message)
        rejected=self.preview(self.document(d,4));self.assertFalse(rejected.success);self.assertIn('next handling step',rejected.message)
        handle=self.wait(self.execute_client.send_goal_async(ExecutePlan.Goal(plan_id=plan.plan_id,hardware_confirmed=False)),5);self.assertFalse(handle.accepted)
        command=self.service(GrabberCommand,'/pinchy_grabber/command',GrabberCommand.Request(command='release',hardware_confirmed=False));self.assertTrue(command.success,command.message);self.pump(.5)
        self.assertIsNone(self.status['pen_handling']['inventory']['held']);self.assertTrue(self.status['pen_handling']['session']['invalid'])
        rejected=self.preview(self.document(d,1));self.assertFalse(rejected.success);self.assertIn('reset',rejected.message.lower())
    def test_04_pickup_sensor_steps_and_manual_retention_confirmation(self):
        import numpy as np,xml.etree.ElementTree as ET
        from std_msgs.msg import Float64
        from pinchy_motion.ik import BoundedIK
        from pinchy_motion.pickup_transit import ROOT
        from pinchy_motion.pickup import poses
        config=json.loads((ROOT/'calibration/arm.json').read_text());root=ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot()
        solver=BoundedIK(root,{n:dict(lower=config['joints'][n]['min_radians'],upper=config['joints'][n]['max_radians']) for n in JOINTS})
        import os
        depth=float(os.environ.get('PINCHY_TEST_PICKUP_DEPTH_M','.01'))
        d=spec();d['session_id']='sensor-pickup';d['settings'].update(insertion_m=depth,calibration_cycles=1,post_grip_check=False);top,bottom=poses(root,dict(d['settings'],holder=d['target_holder']));contact_depth=os.environ.get('PINCHY_TEST_CONTACT_DEPTH_M');contact_height=top[2,3]-float(contact_depth) if contact_depth else bottom[2,3]+.0015;active=[False]
        def voltage():
            height=solver.evaluate([self.state[n] for n in JOINTS])[0][2,3]
            self.voltage.publish(Float64(data=3.10 if active[0] and height<contact_height else 3.43))
        timer=self.node.create_timer(.02,voltage);events=[]
        try:
            for index,row in enumerate(sequence(d)):
                if row['kind'] in ('preinsert','touch'):active[0]=True
                plan=self.preview(self.document(d,index));self.assertTrue(plan.success,f"{index} {row['kind']}: {plan.message}")
                result=self.execute(plan);self.assertTrue(result.result.success,f"{row['kind']}: {result.result.message}");self.pump(.35)
                if row['kind']=='extract':active[0]=False
                if row['kind']=='grip':self.assertIsNone(self.status['pen_handling']['inventory']['held']);self.assertFalse(self.grip['pwm_enabled'])
                events.append(row['kind'])
            self.assertEqual(self.status['pen_handling']['inventory']['held'],3);self.assertAlmostEqual(self.state['wrist_roll'],0.,delta=.002)
            self.assertEqual(len(self.status['pen_handling']['session']['contacts']),1);self.assertEqual(len(self.status['pen_handling']['session']['baselines']),1 if __import__('pinchy_motion.tool_payload',fromlist=['vertical_extraction_ignores_pen']).vertical_extraction_ignores_pen() else 2)
            (self.folder/'stepwise_sensor_pickup.json').write_text(json.dumps(dict(physical_motion=False,mock_sensor_contact_height_m=float(contact_height),insertion_m=depth,events=events,handling=self.status['pen_handling']),indent=2)+'\n')
        finally:active[0]=False;self.node.destroy_timer(timer);self.voltage.publish(Float64(data=3.43))

def load_tests(loader,tests,pattern):return unittest.TestSuite(HandlingSystem(name) for name in ['test_01_lift_from_zero_without_planning_impossible_later_insertion','test_02_return_marker_three_via_hover_release_and_manual_confirmation','test_03_out_of_order_step_and_external_same_command_invalidate_old_plans','test_04_pickup_sensor_steps_and_manual_retention_confirmation'])
if __name__=='__main__':unittest.main()
