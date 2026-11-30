#!/usr/bin/python3
"""Separate job UI, offscreen and mock clients; never commands a motor."""
import json,time,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import rclpy
from rclpy.context import Context
from python_qt_binding.QtWidgets import QApplication
from pinchy_jobs.panel import JobPanel

ROOT=Path(__file__).resolve().parents[1]


class JobPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])
    def setUp(self):
        self.context=Context();rclpy.init(context=self.context,domain_id=217);self.node=rclpy.create_node('job_panel_unit',context=self.context)
        self.window=JobPanel(self.node);self.window.timer.stop();self.window.load_path(ROOT/'src/pinchy_jobs/examples/01_two_air_strokes.json')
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


if __name__=='__main__':unittest.main()
