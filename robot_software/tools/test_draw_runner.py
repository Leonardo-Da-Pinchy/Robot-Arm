import json,os,shutil,sys,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
ROOT=Path(__file__).resolve().parents[1]
TMP=Path(tempfile.mkdtemp(prefix='draw_runner_test_'))
shutil.copy(ROOT/'calibration/drawing_setup.json',TMP/'drawing_setup.json');os.environ['PINCHY_DRAWING_SETUP']=str(TMP/'drawing_setup.json')
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import rclpy
from rclpy.context import Context
from python_qt_binding.QtWidgets import QApplication
from pinchy_jobs import draw_runner as dr
from pinchy_web_bridge.inbox import Inbox
from pinchy_motion.drawing_surfaces import read_setup

SQUARE=[[-10.,-10.],[10.,-10.],[10.,10.],[-10.,10.]]
def drawing(job_id,obj='plane_45_deg',patch='plane_45_deg.slope',extent=(70,70)):
    from pinchy_motion.drawing_surfaces import PATCHES
    return dict(format='pinchy.drawing_job',version=1,job_id=job_id,title='Test '+job_id,created_at='2026-12-09T00:00:00Z',extent_mm=list(PATCHES[patch]['extent_mm']),
        target=dict(object=obj,face=PATCHES[patch]['face'],patch_id=patch,catalog_version='s-test'),strokes=[SQUARE,[[0.,0.],[5.,5.]]],
        stats=dict(stroke_count=2,point_count=6,draw_length_mm=67.1,travel_length_mm=14.1),content_sha256='0'*64)
def inbox_with(*jobs):
    box=Inbox(tempfile.mkdtemp(dir=TMP))
    for job in jobs:
        box.store(job['job_id'],json.dumps(job).encode(),'received');box.append(job['job_id'],'converted','ok');box.append(job['job_id'],'awaiting_operator','waiting',part=1,parts=1)
    return box
def done(value):return NS(add_done_callback=lambda fn:fn(NS(result=lambda:value)))

class LogicTests(unittest.TestCase):
    def test_rows_list_every_job_with_state_newest_first(self):
        box=inbox_with(drawing('a1'),drawing('b2'));box.append('a1','skipped','no')
        rows=dr.job_rows(box);self.assertEqual({r['job_id']:r['state'] for r in rows},dict(a1='skipped',b2='awaiting_operator'));self.assertEqual(rows[0]['object'],'plane_45_deg')
    def test_prepare_converts_with_current_setup_and_rejects_wrong_object(self):
        box=inbox_with(drawing('a1'));setup=read_setup(TMP/'drawing_setup.json');parts,first,reportable=dr.prepare(box,'a1',setup)
        self.assertEqual(first,1);self.assertTrue(reportable);self.assertTrue(all(s['kind'] in ('stroke','pen_up') for p in parts for s in p['steps']))   # no grabbing
        self.assertEqual(box.conversion('a1')['parts'],len(parts))
        with self.assertRaises(ValueError):dr.prepare(box,'a1',dict(setup,mounted=dict(object='cube',seating_yaw_deg=0),enabled_patches=['cube.top']))
    def test_finished_job_is_a_local_rerun_that_writes_no_events(self):
        box=inbox_with(drawing('a1'));box.append('a1','planning','p',part=1,parts=1);box.append('a1','executing','e',part=1,parts=1);box.append('a1','completed','d',part=1,parts=1);count=len(box.events('a1'))
        parts,first,reportable=dr.prepare(box,'a1',read_setup(TMP/'drawing_setup.json'));self.assertFalse(reportable);self.assertEqual(first,1)
        dr.Reporter(box,'a1',len(parts),reportable).event('planning','x',1);self.assertEqual(len(box.events('a1')),count)

class WindowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([]);cls.Window=dr.window_class()
    def setUp(self):
        self.context=Context();rclpy.init(context=self.context,domain_id=209);self.node=rclpy.create_node('draw_runner_test',context=self.context)
        self.box=inbox_with(drawing('a1'));self.w=self.Window(self.node,self.box);self.w.timer.stop()
        w=self.w;w.status=dict(ready=True,hardware=False);w.ready=lambda:True;w.planner=Mock();w.planner.service_is_ready.return_value=True;w.execution=Mock();w.stopper=Mock()
        w.platform.save=lambda checked=False,on_done=None:on_done(True,'shown');w.table.selectRow(0)
    def tearDown(self):self.node.destroy_node();rclpy.shutdown(context=self.context)
    def plan_result(self,success=True):return done(NS(success=success,message='ready' if success else 'unreachable',plan_id='p',steps_report_json='[]'))
    def test_selecting_a_job_selects_its_object(self):
        self.w.platform.select_object('cube');self.w.table.clearSelection();self.w.table.selectRow(0);self.assertEqual(self.w.platform.object.currentData(),'plane_45_deg')
    def test_whole_drawing_plans_executes_and_reports_completed(self):
        w=self.w;w.planner.call_async.return_value=self.plan_result();goal=NS(accepted=True,get_result_async=lambda:done(NS(result=NS(success=True,message='ok'))))
        w.execution.send_goal_async.return_value=done(goal);w.start(True)
        self.assertIsNone(w.run);self.assertIn('DONE',w.notice.text());self.assertEqual(self.box.state('a1'),'completed')
        self.assertEqual([e['state'] for e in self.box.events('a1')][-3:],['planning','executing','completed'])
        sent=json.loads(w.planner.call_async.call_args[0][0].job_json);self.assertTrue(all(s['kind'] in ('stroke','pen_up') for s in sent['steps']))
    def test_preview_only_never_executes_or_reports(self):
        w=self.w;w.planner.call_async.return_value=self.plan_result();w.start(False);w.execution.send_goal_async.assert_not_called();self.assertEqual(self.box.state('a1'),'awaiting_operator');self.assertIn('Nothing moved',w.notice.text())
    def test_plan_failure_is_reported_and_nothing_executes(self):
        w=self.w;w.planner.call_async.return_value=self.plan_result(False);w.start(True);w.execution.send_goal_async.assert_not_called();self.assertEqual(self.box.state('a1'),'plan_failed');self.assertIn('NOT DRAWN',w.notice.text())
    def test_execution_failure_is_reported_as_stopped(self):
        w=self.w;w.planner.call_async.return_value=self.plan_result();w.execution.send_goal_async.return_value=done(NS(accepted=True,get_result_async=lambda:done(NS(result=NS(success=False,message='Stop')))))
        w.start(True);self.assertEqual(self.box.state('a1'),'stopped');self.assertIsNone(w.run)
    def test_hardware_needs_confirmation_and_scene_failure_blocks_planning(self):
        w=self.w;w.status['hardware']=True;w.start(True);w.planner.call_async.assert_not_called()
        w.status['hardware']=False;w.platform.save=lambda checked=False,on_done=None:on_done(False,'no server');w.start(True);w.planner.call_async.assert_not_called();self.assertIn('NOT DRAWN',w.notice.text())

if __name__=='__main__':unittest.main()
