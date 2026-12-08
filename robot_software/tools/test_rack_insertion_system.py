#!/usr/bin/python3
"""Full nominal rack depth on all three holders, isolated mock hardware only."""
import json,subprocess,os,unittest,time
from test_ordered_job_system import OrderedSystem
from pinchy_motion.pickup_transit import ROOT,defaults
from migrate_table_for_2026_12_02 import calibrated

class RackInsertionSystem(OrderedSystem):
    def test_full_depth_all_holders_and_saved_joint_corridors(self):
        model=self.folder/'corrected-calibrated-model.urdf';model.write_text(calibrated((ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text(),json.loads((ROOT/'calibration/arm.json').read_text())))
        report=self.folder/'rack-cache.json'
        # Writes reviewed nominal planning angles only; no motor/ADC/PWM calls.
        result=subprocess.run(['/usr/bin/python3',str(ROOT/'tools/cache_rack_poses.py'),'--model',str(model),'--save','--report',str(report)],env=dict(os.environ,ROS_DOMAIN_ID=str(self.domain)),capture_output=True,text=True,timeout=240)
        (self.folder/'rack-cache.log').write_text(result.stdout+result.stderr);self.assertEqual(result.returncode,0,result.stderr)
        results=json.loads(report.read_text());self.assertTrue(all(v['found'] for v in results.values()),results)
        runs=[]
        for holder in ('pen_hole_1','pen_hole_2','pen_hole_3'):
            d=dict(schema_version=2,job_id='full-depth-'+holder,steps=[dict(step_id='pickup',kind='pickup',pickup=dict(holder=holder,use_staging=True,insertion_m=.06,stop_on_contact=False,require_contact=False,staging_joint_deg=defaults()['staging_joint_deg']))])
            began=time.monotonic();plan=self.preview(d);self.assertTrue(plan.success,holder+': '+plan.message);planning=time.monotonic()-began
            result=self.execute(plan);self.assertTrue(result.result.success,holder+': '+result.result.message)
            runs.append(dict(holder=holder,insertion_m=.06,planning_s=planning,duration_s=plan.duration,message=result.result.message));print(runs[-1],flush=True)
        (self.folder/'full_depth_runs.json').write_text(json.dumps(dict(physical_motion=False,runs=runs),indent=2)+'\n')
    def test_new_obstacle_rejects_cached_full_corridor_without_moving(self):
        # A cached full corridor must not bypass a newly introduced obstacle.
        self.add_box('blocked-rack-insertion',[.0198353,.122,.035],size=.012)
        try:
            before=dict(self.state);d=dict(schema_version=2,job_id='blocked-full-depth',steps=[dict(step_id='pickup',kind='pickup',pickup=dict(holder='pen_hole_1',use_staging=True,insertion_m=.06,stop_on_contact=False,require_contact=False,staging_joint_deg=defaults()['staging_joint_deg']))])
            rejected=self.preview(d);self.assertFalse(rejected.success);self.assertFalse(rejected.plan_id)
            for name,value in before.items():self.assertAlmostEqual(self.state[name],value,delta=.002)
        finally:self.add_box('blocked-rack-insertion',[0.,0.,0.],remove=True)

def load_tests(loader,tests,pattern):return unittest.TestSuite([RackInsertionSystem(name) for name in ('test_full_depth_all_holders_and_saved_joint_corridors','test_new_obstacle_rejects_cached_full_corridor_without_moving')])
if __name__=='__main__':unittest.main()
