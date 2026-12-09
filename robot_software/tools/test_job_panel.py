#!/usr/bin/python3
"""Separate job UI, offscreen and mock clients; never commands a motor."""
import json,os,tempfile,time,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import rclpy
from rclpy.context import Context
from python_qt_binding.QtWidgets import QApplication
from pinchy_jobs.panel import JobPanel

ROOT=Path(__file__).resolve().parents[1]


class JobPanelTests(unittest.TestCase):
    def test_startup_placeholder_does_not_clamp_sixty_but_real_limit_does(self):
        w=self.window;w.speed.setValue(60.);w.status=dict(hardware=False,ready=False,joint_limits_available=False,max_speed_deg_s=30,max_acceleration_deg_s2=180);w.status_at=time.monotonic();w.tick();self.assertEqual(w.speed.value(),60.)
        w.status.update(joint_limits_available=True);w.tick();self.assertEqual(w.speed.value(),30.)
        # A raised cap restores the requested 60 instead of keeping the clamp.
        w.status.update(max_speed_deg_s=92.14);w.tick();self.assertEqual(w.speed.value(),60.)
        w.speed.setValue(45.);w.status.update(max_speed_deg_s=30);w.tick();w.status.update(max_speed_deg_s=92.14);w.tick();self.assertEqual(w.speed.value(),45.)
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])
    def setUp(self):
        self.context=Context();rclpy.init(context=self.context,domain_id=217);self.node=rclpy.create_node('job_panel_unit',context=self.context)
        self.window=JobPanel(self.node);self.window.timer.stop();self.assertEqual(self.window.speed.value(),60.);self.window.load_path(ROOT/'src/pinchy_jobs/examples/01_two_air_strokes.json')
    def tearDown(self):
        self.window.busy=False;self.window.executing=False;self.window.timer.stop();self.window.executor.shutdown();self.window.close();self.app.processEvents();self.node.destroy_node();self.context.shutdown()
    def test_loaded_job_and_table_edits_preserve_format_and_invalidate_preview(self):
        w=self.window;self.assertEqual(w.steps.count(),4);self.assertEqual(w.document()['steps'][0]['point_set']['tcp_min_speed_m_s'],.004)
        w.plan_id='old';w.poses.item(0,0).setText('0.4');self.assertFalse(w.plan_id)
        self.assertAlmostEqual(w.document()['steps'][0]['point_set']['waypoints'][0]['xyz'][0],.4)
        w.steps.setCurrentRow(1);self.assertEqual(w.document()['steps'][1]['point_set']['tcp_min_speed_m_s'],0.)
    def test_plan_and_speed_edits_do_not_execute_or_write_pwm(self):
        w=self.window;w.status={'ready':True,'hardware':False};w.status_at=time.monotonic();w.planner=Mock();w.execution=Mock();w.grabber=Mock()
        w.plan();self.assertTrue(w.busy);request=w.planner.call_async.call_args.args[0];self.assertEqual(len(json.loads(request.job_json)['steps']),4)
        w.execution.send_goal_async.assert_not_called();w.grabber.call_async.assert_not_called()
    def test_late_preview_after_stop_or_edit_cannot_restore_execute_token(self):
        w=self.window;generation=w.generation;w.invalidate()
        future=SimpleNamespace(result=lambda:SimpleNamespace(success=True,plan_id='stale',message='old'))
        w.planned(future,generation);self.assertFalse(w.plan_id)
    def test_invalid_band_is_rejected_before_calling_planner(self):
        w=self.window;w.status={'ready':True,'hardware':False};w.status_at=time.monotonic();w.planner=Mock();w.minimum.setValue(19);w.maximum.setValue(18)
        w.plan();w.planner.call_async.assert_not_called();self.assertIn('Minimum',w.notice.text())
    def test_execute_waits_for_pending_grab_to_finish(self):
        w=self.window;w.plan_id='valid';w.execution=Mock();w.grabber_status={'grab_pending':True}
        w.execute();w.execution.send_goal_async.assert_not_called();self.assertEqual(w.plan_id,'valid')

    def test_air_job_load_groups_all_four_steps_without_motion(self):
        w=self.window;w.execution=Mock();w.load_path(ROOT/'src/pinchy_jobs/examples/01_two_air_strokes.json')
        self.assertEqual(w.steps.count(),4);self.assertEqual(len(w.document()['steps']),4);w.execution.send_goal_async.assert_not_called()

    def test_complete_run_selector_and_nonmotion_operations_do_not_move(self):
        w=self.window;w.execution=Mock();w.grabber=Mock()
        original=w.job['job_id'];w.add_operation('pickup');self.assertEqual(w.document()['steps'][-1]['kind'],'pickup')
        w.add_operation('grab');w.add_operation('wait');self.assertEqual(w.steps.count(),7)
        w.new_job();self.assertIn(original,w.library.jobs);self.assertFalse(w.job['steps'])
        w.job_selector.setCurrentIndex(w.job_selector.findData(original))
        self.assertEqual(len(w.document()['steps']),7);self.assertFalse(w.plan_id)
        w.execution.send_goal_async.assert_not_called();w.grabber.call_async.assert_not_called()

    def test_unreachable_or_nonmotion_rows_have_no_editable_pose_table(self):
        w=self.window;w.add_operation('pickup');self.assertEqual(w.poses.rowCount(),0)
        w.append_current();self.assertEqual(w.poses.rowCount(),0)
        w.add_operation('release');self.assertEqual(w.document()['steps'][-1]['kind'],'release')

    def test_pressure_selection_invalidates_and_lift_clears_stroke_only_mode(self):
        w=self.window;w.plan_id='old';w.pressure_mode.setCurrentIndex(w.pressure_mode.findData('supervise'))
        self.assertFalse(w.plan_id);self.assertEqual(w.document()['steps'][0]['pressure'],'supervise')
        w.kind.setCurrentIndex(w.kind.findData('pen_up'))
        self.assertNotIn('pressure',w.document()['steps'][0])

    def test_drag_tilt_box_defaults_zero_saves_selected_stroke_and_invalidates(self):
        w=self.window;self.assertEqual(w.drag_tilt.value(),0.)
        w.plan_id='old';w.drag_tilt.setValue(5.)
        self.assertFalse(w.plan_id);self.assertEqual(w.document()['steps'][0]['point_set']['drag_tilt_deg'],5.)
        w.steps.setCurrentRow(1);self.assertEqual(w.drag_tilt.value(),0.);self.assertFalse(w.drag_tilt.isEnabled())
        w.steps.setCurrentRow(0);self.assertEqual(w.drag_tilt.value(),5.)
        w.kind.setCurrentIndex(w.kind.findData('pen_up'));self.assertEqual(w.document()['steps'][0]['point_set']['drag_tilt_deg'],0.)


class WebsiteInboxTests(unittest.TestCase):
    """The job window's website row: loading a part and the events it records."""
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])
    def setUp(self):
        from pinchy_web_bridge.inbox import Inbox
        from pinchy_web_bridge import validate
        from pinchy_motion.drawing_surfaces import read_setup,catalog
        from pinchy_motion.drawing_jobs import convert
        self.folder=tempfile.TemporaryDirectory();self.previous=os.environ.get('PINCHY_INBOX');os.environ['PINCHY_INBOX']=self.folder.name
        setup=read_setup(ROOT/'calibration/drawing_setup.json')
        job=json.loads((ROOT.parent/'interfaces/drawing_job/examples/drawing_job.example.json').read_text())
        job['target']['catalog_version']=catalog(setup)['catalog_version'];job['content_sha256']=validate.content_hash(job)
        setup['drawing']['max_part_steps']=4  # two parts for the example's four strokes
        result=convert(job,setup);self.job_id=job['job_id'];self.inbox=Inbox()
        self.inbox.store(self.job_id,json.dumps(job).encode(),'received');self.inbox.write_conversion(self.job_id,result['parts'],result['summary'])
        self.inbox.append(self.job_id,'converted',parts=2);self.inbox.append(self.job_id,'awaiting_operator',part=1,parts=2)
        self.context=Context();rclpy.init(context=self.context,domain_id=218);self.node=rclpy.create_node('job_panel_inbox_unit',context=self.context)
        self.window=JobPanel(self.node);self.window.timer.stop()
    def tearDown(self):
        self.window.busy=False;self.window.executing=False;self.window.timer.stop();self.window.executor.shutdown();self.window.close();self.app.processEvents();self.node.destroy_node();self.context.shutdown()
        if self.previous is None:os.environ.pop('PINCHY_INBOX',None)
        else:os.environ['PINCHY_INBOX']=self.previous
        self.folder.cleanup()
    def states(self):return [e['state'] for e in self.inbox.events(self.job_id)]
    def finish(self,success=True):
        w=self.window;w.busy=w.executing=True
        w.finished(SimpleNamespace(result=lambda:SimpleNamespace(status=4 if success else 5,result=SimpleNamespace(success=success,message='done' if success else 'Stopped by operator'))))
    def test_parts_are_loaded_planned_and_reported_without_motion(self):
        w=self.window;rows=w.inbox_controls;rows.tick()
        self.assertEqual(rows.selector.count(),1);self.assertIn('NOT measured',rows.info.text())
        self.assertEqual(json.loads((Path(self.folder.name)/'session.json').read_text())['session'],'mock')
        rows.load_next();self.assertEqual(w.library_active,self.job_id+'.p1of2');self.assertEqual(w.steps.count(),4)
        w.status={'ready':True,'hardware':False};w.status_at=time.monotonic();w.planner=Mock();w.execution=Mock()
        w.plan();self.assertEqual(self.states()[-1],'planning')
        w.planned(SimpleNamespace(result=lambda:SimpleNamespace(success=False,plan_id='',message='No IK at /home/x/y.json')),w.generation)
        self.assertEqual(self.states()[-1],'plan_failed');self.assertNotIn('/home',json.dumps(self.inbox.events(self.job_id)))
        w.plan();self.assertEqual(self.states()[-2:],['awaiting_operator','planning'])
        w.planned(SimpleNamespace(result=lambda:SimpleNamespace(success=True,plan_id='p1',message='ok')),w.generation)
        w.accepted(SimpleNamespace(result=lambda:SimpleNamespace(accepted=True,get_result_async=lambda:Mock())))
        self.assertEqual(self.states()[-1],'executing');self.finish()
        self.assertEqual(self.states()[-1],'awaiting_operator');self.assertEqual(self.inbox.events(self.job_id)[-1]['progress'],.5)
        rows.load_next();self.assertEqual(w.library_active,self.job_id+'.p2of2')
        w.plan();w.planned(SimpleNamespace(result=lambda:SimpleNamespace(success=True,plan_id='p2',message='ok')),w.generation)
        w.accepted(SimpleNamespace(result=lambda:SimpleNamespace(accepted=True,get_result_async=lambda:Mock())));self.finish(False)
        self.assertEqual(self.states()[-1],'stopped')
        w.plan();w.planned(SimpleNamespace(result=lambda:SimpleNamespace(success=True,plan_id='p3',message='ok')),w.generation)
        w.accepted(SimpleNamespace(result=lambda:SimpleNamespace(accepted=True,get_result_async=lambda:Mock())));self.finish()
        self.assertEqual(self.states()[-1],'completed');rows.refreshed=0.;rows.tick();self.assertEqual(rows.selector.count(),0)
        w.execution.send_goal_async.assert_not_called()
        self.assertEqual([e['seq'] for e in self.inbox.events(self.job_id)],list(range(1,len(self.states())+1)))
    def test_other_jobs_do_not_report_and_no_inbox_means_no_writes(self):
        w=self.window;rows=w.inbox_controls;rows.tick();rows.load_next()
        w.load_path(ROOT/'src/pinchy_jobs/examples/01_two_air_strokes.json')
        w.status={'ready':True,'hardware':False};w.status_at=time.monotonic();w.planner=Mock();w.plan()
        self.assertEqual(self.states()[-1],'awaiting_operator')  # a local job's planning is not a website event
        os.environ['PINCHY_INBOX']=str(Path(self.folder.name)/'missing');rows.connect_inbox()
        self.assertIsNone(rows.inbox);self.assertFalse((Path(self.folder.name)/'missing').exists())


if __name__=='__main__':unittest.main()
