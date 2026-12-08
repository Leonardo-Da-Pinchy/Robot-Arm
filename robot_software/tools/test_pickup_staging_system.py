#!/usr/bin/python3
"""Complete staged pickup on mock hardware only; no physical motor/ADC/PWM access."""
import json,math,unittest
from test_ordered_job_system import OrderedSystem
from pinchy_motion.pickup_transit import defaults
from pinchy_bringup.control_contract import JOINTS

class PickupStagingSystem(OrderedSystem):
    def test_staged_geometric_pickup_preview_and_execution(self):
        # Shallow air insertion tests operation ordering; this is not physical
        # pen seating or a claim that the full 60 mm nominal descent is feasible.
        data=dict(schema_version=2,job_id='staged-shallow-air-pickup',steps=[dict(step_id='pickup',kind='pickup',pickup=dict(holder='pen_hole_3',use_staging=True,insertion_m=.015,stop_on_contact=False,require_contact=False,staging_joint_deg=defaults()['staging_joint_deg']))])
        before=dict(self.state);plan=self.preview(data);self.assertTrue(plan.success,plan.message)
        for name in JOINTS:self.assertAlmostEqual(self.state[name],before[name],delta=.002)
        result=self.execute(plan);self.assertTrue(result.result.success,result.result.message)
        self.pump(.4)
        for name,value in zip(JOINTS,defaults()['staging_joint_deg']):self.assertAlmostEqual(self.state[name],math.radians(value),delta=.002)
        self.assertFalse(self.grip['pwm_enabled']);self.assertEqual(self.grip['last_command'],'grab')
        events=[]
        for line in (self.folder/'launch-0.log').read_text().splitlines():
            if 'JOB_EVENT ' not in line:continue
            try:row=json.loads(line.split('JOB_EVENT ',1)[1])
            except ValueError:continue
            if row.get('job_id')==data['job_id'] and row.get('event')=='operation_started':events.append(row['name'])
        self.assertTrue(any('move clear to rack' in name for name in events));self.assertIn('joint-line return to rack staging',events[-1])
        (self.folder/'staged_execution.json').write_text(json.dumps(dict(hardware='mock only',physical_motion=False,insertion_m=.015,duration_s=plan.duration,events=events,final_joints=self.state,message=result.result.message),indent=2)+'\n')

def load_tests(loader,tests,pattern):return unittest.TestSuite([PickupStagingSystem('test_staged_geometric_pickup_preview_and_execution')])
if __name__=='__main__':unittest.main()
