#!/usr/bin/python3
"""Complete jobs on isolated mock/generated PTY only; never physical hardware."""
import copy,json,os,time,unittest
import numpy as np
from std_srvs.srv import Trigger
from pinchy_motion.job_files import read
from pinchy_motion_interfaces.srv import PlanJob
from test_cartesian import CartesianFixture,ROOT,JOINTS


class JobSystem(CartesianFixture,unittest.TestCase):
    hardware=os.environ.get('PINCHY_JOB_TEST_EMULATED')=='1'
    def data(self):return read(ROOT/'src/pinchy_jobs/examples/01_two_air_strokes.json')
    def preview(self,data=None):return self.service(PlanJob,'/pinchy_motion/plan_job',PlanJob.Request(job_json=json.dumps(data or self.data())),seconds=440)
    def test_01_complete_preview_execution_single_use_and_status(self):
        before=dict(self.state);plan=self.preview();self.assertTrue(plan.success,plan.message)
        for n in JOINTS:self.assertAlmostEqual(before[n],self.state[n],delta=.002)
        steps=json.loads(plan.steps_report_json);self.assertEqual(len(steps),4)
        for a,b in zip(steps,steps[1:]):self.assertAlmostEqual(a['end_s'],b['start_s'],places=7)
        self.assertEqual(self.status.get('safety'),'READY')
        handle=self.execute(plan,wait=False);future=handle.get_result_async();seen=set();deadline=time.monotonic()+plan.duration+40
        while not future.done() and time.monotonic()<deadline:
            self.pump(.05);job=self.status.get('job') or {}
            if job.get('state')=='executing':seen.add(job.get('step_index'))
        self.assertTrue(future.done());result=future.result();self.assertTrue(result.result.success,result.result.message)
        self.pump(.4);self.assertEqual(self.status['job']['state'],'completed');self.assertTrue({0,1,2,3}.issubset(seen),seen)
        from pinchy_motion_interfaces.action import ExecutePlan
        replay=self.wait(self.execute_client.send_goal_async(ExecutePlan.Goal(plan_id=plan.plan_id,hardware_confirmed=self.hardware)),5)
        self.assertFalse(replay.accepted)
        (self.folder/'job_execution_report.json').write_text(json.dumps(dict(success=True,hardware='PTY emulator' if self.hardware else 'mock',physical_motors_moved=False,
            duration_s=plan.duration,steps=steps,step_indices_seen=sorted(seen),consumed_plan_replay_rejected=True,endpoint_message=result.result.message),indent=2)+'\n')
    def test_02_later_step_failure_discards_entire_job_without_moving(self):
        data=self.data();data['steps'][1]['kind']='stroke';data['steps'][1]['point_set']['plan_pen_up_approach']=True;data['steps'][1]['point_set']['waypoints'][0]['contact']=True
        before=dict(self.state);plan=self.preview(data);self.assertFalse(plan.success);self.assertFalse(plan.plan_id)
        self.assertTrue('pen-up' in plan.message or 'Contact' in plan.message,plan.message)
        for n in JOINTS:self.assertAlmostEqual(before[n],self.state[n],delta=.002)
    def test_03_scene_change_and_cancel_retain_shared_gateway_behavior(self):
        data=self.data();data['steps']=data['steps'][:1];plan=self.preview(data);self.assertTrue(plan.success,plan.message)
        self.add_box('job_scene_change',[.8,.8,.8])
        try:
            result=self.execute(plan);self.assertFalse(result.result.success);self.assertIn('Scene changed',result.result.message)
        finally:self.add_box('job_scene_change',[0.,0.,0.],remove=True)
        self.pump(.3);plan=self.preview(data);self.assertTrue(plan.success,plan.message)
        before=dict(self.state);handle=self.execute(plan,wait=False);self.wait_for_motion(before)
        self.assertTrue(self.wait(handle.cancel_goal_async(),5).goals_canceling)
        result=self.wait(handle.get_result_async(),15);self.assertEqual(result.status,5)
        self.pump(.4);self.assertEqual(self.status['job']['state'],'stopped')
        held=dict(self.state);self.pump(.5)
        for n in JOINTS:self.assertAlmostEqual(held[n],self.state[n],delta=.003)

    def test_04_job_window_plans_and_executes_via_shared_gateway(self):
        from python_qt_binding.QtWidgets import QApplication
        from rclpy.parameter import Parameter
        from pinchy_jobs.panel import JobPanel
        app=QApplication.instance() or QApplication([])
        node=self.node.__class__('job_window_system',context=self.context,parameter_overrides=[Parameter('hardware',value=self.hardware)])
        window=JobPanel(node);window.load_path(ROOT/'src/pinchy_jobs/examples/01_two_air_strokes.json');window.physical.setChecked(self.hardware)
        try:
            deadline=time.monotonic()+10
            while not window.status.get('ready') and time.monotonic()<deadline:app.processEvents();self.pump(.02)
            self.assertTrue(window.status.get('ready'));before=dict(self.state);window.plan();self.assertTrue(window.busy)
            deadline=time.monotonic()+300
            while window.busy and time.monotonic()<deadline:app.processEvents();self.pump(.02)
            self.assertFalse(window.busy);self.assertTrue(window.plan_id,window.notice.text())
            for n in JOINTS:self.assertAlmostEqual(before[n],self.state[n],delta=.002)
            window.execute();self.assertTrue(window.executing);deadline=time.monotonic()+90
            while window.executing and time.monotonic()<deadline:app.processEvents();self.pump(.02)
            self.assertFalse(window.executing);self.assertIn('Controller completed',window.notice.text());self.assertFalse(window.plan_id)
            window.grab().save(str(self.folder/'job_window.png'))
        finally:
            window.busy=window.executing=False;window.timer.stop();window.executor.shutdown();window.close();app.processEvents();node.destroy_node()


def load_tests(loader,tests,pattern):return unittest.TestSuite(JobSystem(n) for n in ('test_01_complete_preview_execution_single_use_and_status','test_02_later_step_failure_discards_entire_job_without_moving','test_03_scene_change_and_cancel_retain_shared_gateway_behavior','test_04_job_window_plans_and_executes_via_shared_gateway'))
if __name__=='__main__':unittest.main()
