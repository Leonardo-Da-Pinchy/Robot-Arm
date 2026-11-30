#!/usr/bin/python3
"""Complete raised-square job execution on saved-limit mock only, never motors."""
import json,os,unittest
from pinchy_motion_interfaces.srv import PlanJob
from pinchy_motion.job_files import read
from test_cartesian import CartesianFixture,ROOT,JOINTS


class RaisedSquareJob(CartesianFixture,unittest.TestCase):
    hardware=False
    @classmethod
    def setUpClass(cls):
        cls.previous_env={key:os.environ.get(key) for key in ('PINCHY_TEST_CALIBRATED_MOCK','PINCHY_TEST_SCENE')}
        os.environ['PINCHY_TEST_CALIBRATED_MOCK']='1'
        os.environ['PINCHY_TEST_SCENE']=str(ROOT/'docs/validation/assembly_2026_11_24/raised_robot_38mm/scene.yaml')
        super().setUpClass()
    @classmethod
    def tearDownClass(cls):
        try:super().tearDownClass()
        finally:
            for key,value in cls.previous_env.items():
                if value is None:os.environ.pop(key,None)
                else:os.environ[key]=value
    def test_all_four_sides_and_lifts_execute_as_one_checked_job(self):
        data=read(ROOT/'docs/validation/assembly_2026_11_24/raised_square_job/job.json')
        before=dict(self.state)
        result=self.service(PlanJob,'/pinchy_motion/plan_job',PlanJob.Request(job_json=json.dumps(data)),seconds=940)
        self.assertTrue(result.success,result.message);self.assertEqual(len(json.loads(result.steps_report_json)),8)
        for n in JOINTS:self.assertAlmostEqual(before[n],self.state[n],delta=.002)
        final=self.execute(result);self.assertTrue(final.result.success,final.result.message)
        self.pump(.5);self.assertEqual(self.status['job']['state'],'completed')
        report=dict(success=True,physical_motors_moved=False,hardware_pwm_enabled=False,scene='hypothetical 38.1 mm raised robot',steps=8,duration_s=result.duration,message=final.result.message)
        (self.folder/'raised_square_execution.json').write_text(json.dumps(report,indent=2)+'\n')


def load_tests(loader,tests,pattern):return unittest.TestSuite([RaisedSquareJob('test_all_four_sides_and_lifts_execute_as_one_checked_job')])


if __name__=='__main__':unittest.main()
