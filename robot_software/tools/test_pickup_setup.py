#!/usr/bin/python3
"""Pickup calibration settings, RViz geometry, UI and bounded branch logic; no hardware."""
import copy,json,tempfile,unittest,threading,xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import numpy as np
import rclpy
from rclpy.context import Context
from python_qt_binding.QtWidgets import QApplication
from pinchy_motion.pickup import normalize_pickup
from pinchy_motion.pickup_setup import PickupSetup,markers
from pinchy_motion import pickup_calibration as pc
from pinchy_motion import job_operations as operations
from rclpy.task import Future
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from pinchy_motion import job_planning as planning
from pinchy_motion.job_files import normalize
from pinchy_bringup.control_contract import JOINTS
ROOT=Path(__file__).resolve().parents[1]

# Nominal-model tests must not consume or change the owner's active teaching.
def setUpModule():
    global teaching_temp,teaching_patch
    from pinchy_motion import rack_teaching as rt
    teaching_temp=tempfile.TemporaryDirectory();teaching_patch=patch.object(rt,'PATH',Path(teaching_temp.name)/'rack.json');teaching_patch.start()
def tearDownModule():
    teaching_patch.stop();teaching_temp.cleanup()

class PickupSetupTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])
    def setUp(self):
        self.context=Context();rclpy.init(context=self.context,domain_id=204);self.node=rclpy.create_node('pickup_setup_test',context=self.context);self.w=PickupSetup(self.node);self.w.timer.stop()
        self.w.root=ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot()
        self.w.held.setCurrentIndex(self.w.held.findData(0))
    def tearDown(self):self.w.busy=False;self.w.close();self.w.executor.shutdown();self.node.destroy_node();self.context.shutdown()
    def test_open_and_geometry_edits_never_plan_execute_or_grip(self):
        w=self.w;w.planner=Mock();w.execution=Mock();w.publisher=Mock();w.show_geometry();w.controls['backoff_m'].setValue(.8)
        w.planner.call_async.assert_not_called();w.execution.send_goal_async.assert_not_called();self.assertTrue(w.publisher.publish.called)
    def test_default_insertion_speed_is_four_mm_per_second(self):
        self.assertEqual(self.w.controls['speed_m_s'].value(),4.)
        self.assertEqual(self.w.settings()['speed_m_s'],.004)
    def test_generated_job_defaults_to_one_touch_without_extra_calibration(self):
        d=normalize(self.w.document());self.assertEqual(d['steps'][0]['kind'],'pen_handling');p=d['steps'][0]['handling']['settings'];self.assertEqual(p['calibration_cycles'],1);self.assertFalse(p['post_grip_check']);self.assertTrue(p['require_contact']);self.assertEqual(d['steps'][0]['handling']['index'],0)
    def test_taught_geometry_loads_depth_and_does_not_add_nominal_seat_offset(self):
        import tempfile
        from pinchy_motion import rack_teaching as rt
        from pinchy_motion.pickup_transit import defaults
        old=defaults()['rack_joint_poses']['pen_hole_1/approach']['insertion_corridor'];record=dict(active=True,model_signature=rt.signature(self.w.root),snapshots={k:dict(joint_radians=old['positions'][i]) for k,i in zip(('top','middle','bottom'),(0,len(old['positions'])//2,-1))});record['review']=rt.review(self.w.root,record)
        with tempfile.TemporaryDirectory() as folder,patch.object(rt,'PATH',Path(folder)/'rack.json'):
            rt.save_holder('pen_hole_1',record);self.w.load_teaching_defaults();settings=self.w.settings();self.assertAlmostEqual(settings['insertion_m'],record['review']['length_m']);from pinchy_motion.pickup import poses
            top,_=poses(self.w.root,settings);np.testing.assert_allclose(top,rt.sample_pose(self.w.root,record['snapshots']['top']),atol=1e-8)
            labels=[m.text for m in self.w.geometry().markers];self.assertIn('Taught maximum insertion',labels);self.assertFalse(any('nominal CAD seat' in s for s in labels))
    def test_markers_use_holder_axis_and_bound_probe_zone(self):
        s=self.w.settings();m=markers(self.w.root,s).markers;self.assertEqual(len(m),8)
        fast,slow=m[:2];self.assertEqual(fast.header.frame_id,'base_link')
        for a,b in [(fast.points[0],fast.points[1]),(slow.points[0],slow.points[1])]:self.assertAlmostEqual(a.x,b.x);self.assertAlmostEqual(a.y,b.y);self.assertGreater(a.z,b.z)
        self.assertAlmostEqual(slow.points[0].z-slow.points[1].z,s['probe_span_m'])
    def test_invalid_corridor_and_cycles_reject(self):
        for settings in [dict(calibration_cycles=4),dict(calibration_cycles=2),dict(calibration_cycles=2,require_contact=True,probe_span_m=.001,backoff_m=.002),dict(post_grip_check=True)]:
            with self.assertRaises(ValueError):normalize_pickup(settings)
    def test_preview_only_plan_cannot_enable_execute(self):
        self.w.busy=True;future=NS(result=lambda:NS(success=True,plan_id='unqualified',message='PREVIEW ONLY',steps_report_json='[{"execution_qualified":false}]'))
        self.w.planned(future,self.w.generation);self.assertFalse(self.w.plan_id)
    def test_hardware_execution_needs_confirmation(self):
        w=self.w;w.hardware=True;w.plan_id='p';w.planned_index=w.cursor;w.execution=Mock();w.execute();w.execution.send_goal_async.assert_not_called()
    def test_preview_does_not_advance_and_successful_execution_highlights_next(self):
        w=self.w;w.planner=Mock();w.execution=Mock();w.planned(NS(result=lambda:NS(success=True,plan_id='p',message='ready',steps_report_json='[]')),w.generation)
        self.assertEqual(w.cursor,0);self.assertIn('NEXT',w.steps.item(0).text())
        w.finished(NS(result=lambda:NS(result=NS(success=True,message='confirmed'))));self.assertEqual(w.cursor,1);self.assertIn('NEXT',w.steps.item(1).text());self.assertIn('✓',w.steps.item(0).text());w.execution.send_goal_async.assert_not_called();w.planner.call_async.assert_not_called()
    def test_run_all_chains_plan_and_execute_and_stops_on_failure(self):
        w=self.w;w.held.setCurrentIndex(1);w.planner=Mock();w.planner.service_is_ready.return_value=True;w.execution=Mock();ok=NS(result=lambda:NS(success=True,plan_id='p',message='ready',steps_report_json='[]'))
        w.run_all();self.assertTrue(w.auto);w.planner.call_async.assert_called_once()
        w.planned(ok,w.generation);w.execution.send_goal_async.assert_called_once();self.assertTrue(w.auto)   # planned -> executes by itself
        w.finished(NS(result=lambda:NS(result=NS(success=True,message='done'))));self.assertEqual(w.cursor,1);self.assertEqual(w.planner.call_async.call_count,2)  # -> plans the next
        w.planned(ok,w.generation);w.finished(NS(result=lambda:NS(result=NS(success=False,message='stopped'))))
        self.assertFalse(w.auto);self.assertTrue(w.needs_reset);self.assertEqual(w.planner.call_async.call_count,2)   # a failure ends the run
    def test_run_all_needs_hardware_confirmation_and_stop_ends_it(self):
        w=self.w;w.held.setCurrentIndex(1);w.planner=Mock();w.planner.service_is_ready.return_value=True;w.hardware=True;w.run_all();self.assertFalse(w.auto);w.planner.call_async.assert_not_called()
        w.hardware=False;w.run_all();self.assertTrue(w.auto);w.stopper=Mock();w.stopper.service_is_ready.return_value=False;w.stop();self.assertFalse(w.auto)
    def test_failure_keeps_current_step_and_requires_reset(self):
        w=self.w;w.finished(NS(result=lambda:NS(result=NS(success=False,message='stopped'))));self.assertEqual(w.cursor,0);self.assertTrue(w.needs_reset);self.assertIn('FAILED',w.steps.item(0).text())
    def test_clicking_a_future_row_cannot_skip_execution_order(self):
        self.w.steps.setCurrentRow(7);self.assertEqual(self.w.document()['steps'][0]['handling']['index'],0)
    def test_unknown_inventory_cannot_plan_or_command_anything(self):
        w=self.w;w.held.setCurrentIndex(0);w.planner=Mock();w.planner.service_is_ready.return_value=True;w.plan();w.planner.call_async.assert_not_called();self.assertIn('Choose Empty',w.notice.text())
    def test_return_geometry_uses_held_slot_and_tip_above_hole(self):
        w=self.w;w.action.setCurrentIndex(w.action.findData('return'));w.held.setCurrentIndex(w.held.findData(3));w.holder.setCurrentIndex(0)
        from pinchy_motion.pickup import drop_pose
        expected=drop_pose(w.root,'pen_hole_3');m=w.geometry().markers;hover=m[1].points[0];np.testing.assert_allclose([hover.x,hover.y,hover.z],expected[:3,3]);self.assertAlmostEqual(hover.y,.2744);self.assertIn('same pickup approach',m[3].text)
    def test_replay_publishes_only_rviz_animation(self):
        w=self.w;w.animation=Mock();w.execution=Mock();w.preview_trajectory=RobotTrajectory()
        w.preview_trajectory.joint_trajectory.joint_names=list(JOINTS);w.preview_trajectory.joint_trajectory.points=[JointTrajectoryPoint(positions=[0.]*6)]
        w.replay();w.animation.publish.assert_called_once();w.execution.send_goal_async.assert_not_called()
        w.invalidate();self.assertIsNone(w.preview_trajectory)

class ProbeTests(unittest.TestCase):
    def fixture(self):
        def fk(q):
            m=np.eye(4);m[:3,3]=[q[1],0,q[0]];m[:3,:3]=np.diag([1,-1,-1]);return m,None,None
        s=NS(hardware=False,actual=dict.fromkeys(JOINTS,0.),hold=NS(commanded=[.002,0.,0.,0.,0.,0.]),ik_solver=NS(evaluate=fk),stage='',job_state={})
        s.force_snapshot=lambda required=False:dict(valid=True,contact=True,voltage_v=2.9,filtered_voltage_v=2.9,sequence=5)
        op=dict(name='calibration',settings=normalize_pickup(dict(calibration_cycles=2,require_contact=True,post_grip_check=True)),trajectory=NS(joint_trajectory=NS(points=[NS(positions=[.003,0,0,0,0,0]),NS(positions=[0.,0,0,0,0,0])])),index=0)
        return s,NS(),dict(job=dict(job_id='test')),op
    def test_two_contacts_and_release_are_recorded_and_repeatability_checked(self):
        s,h,r,o=self.fixture();contacts=iter([.001,.00105])
        def contact(*args):
            q=[next(contacts),0.,0.,0.,0.,0.];s.hold.commanded=q;s.actual=dict(zip(JOINTS,q));return dict(held=q,contact=True)
        with patch.object(pc,'guard'),patch.object(pc,'sample_baseline',return_value=dict(median_v=3.43)),patch.object(pc,'save_report'),patch.object(pc,'segment',side_effect=contact),patch.object(pc,'unload',return_value=dict(held=[.002,0,0,0,0,0])):
            branch=pc.calibrate_probe(s,h,r,o)
        self.assertEqual(len(branch['report']['contacts']),2);self.assertEqual(len(branch['report']['releases']),1);self.assertAlmostEqual(branch['report']['contact_height_spread_m'],.00005);self.assertFalse(branch['report']['tcp_correction_applied'])
    def test_inconsistent_seating_fails_before_any_grip(self):
        s,h,r,o=self.fixture();contacts=iter([.001,.002])
        def contact(*args):
            q=[next(contacts),0.,0.,0.,0.,0.];s.actual=dict(zip(JOINTS,q));return dict(held=q,contact=True)
        with patch.object(pc,'guard'),patch.object(pc,'sample_baseline',return_value={}),patch.object(pc,'save_report'),patch.object(pc,'segment',side_effect=contact),patch.object(pc,'unload',return_value=dict(held=[.003,0,0,0,0,0])):
            with self.assertRaisesRegex(RuntimeError,'not repeatable'):pc.calibrate_probe(s,h,r,o)
    def test_conditional_segment_cannot_leave_previewed_line(self):
        s,h,r,o=self.fixture();target=pc.pose(s,[.001,.001,0.,0.,0.,0.])
        with patch.object(pc,'guard'):
            with self.assertRaisesRegex(RuntimeError,'corridor'):pc.segment(s,h,r,o,[.002,0,0,0,0,0],target,'contact')
    def test_already_unloaded_never_creates_a_new_movement(self):
        s,h,r,o=self.fixture();s.force_snapshot=lambda **k:dict(contact=False)
        with patch.object(pc,'segment') as move:self.assertTrue(pc.unload(s,h,r,o,[.002,0,0,0,0,0])['released']);move.assert_not_called()

    def test_post_grip_check_records_shift_without_changing_tcp(self):
        s,h,r,o=self.fixture();s.actual=dict(zip(JOINTS,[.0011,0,0,0,0,0]));s.hold.commanded=list(s.actual.values())
        branch=dict(report=dict(contacts=[dict(modeled_tip_xyz_m=[0,0,.001])]))
        with patch.object(pc,'unload',return_value=dict(held=[.002,0,0,0,0,0])),patch.object(pc,'sample_baseline',return_value=dict(median_v=3.43)),patch.object(pc,'segment',return_value=dict(held=s.hold.commanded)),patch.object(pc,'save_report'):
            result=pc.verify_grip(s,h,r,o,branch)
        self.assertEqual(result['report']['state'],'post_grip_checked');self.assertAlmostEqual(abs(result['report']['post_grip_contact_shift_m']),.0001)
        self.assertNotIn('post_grip_contact',branch['report'])

    def test_post_grip_shift_outside_tolerance_stops(self):
        s,h,r,o=self.fixture();s.actual=dict(zip(JOINTS,[.002,0,0,0,0,0]))
        branch=dict(report=dict(contacts=[dict(modeled_tip_xyz_m=[0,0,.001])]))
        with patch.object(pc,'unload',return_value=dict(held=[.003,0,0,0,0,0])),patch.object(pc,'sample_baseline',return_value={}),patch.object(pc,'segment',return_value=dict(held=[.002,0,0,0,0,0])),patch.object(pc,'save_report'):
            with self.assertRaisesRegex(RuntimeError,'shifted'):pc.verify_grip(s,h,r,o,branch)

class SensorStopTests(unittest.TestCase):
    def fixture(self,complete=False):
        def done(value):f=Future();f.set_result(value);return f
        result=done(NS(status=4,result=NS(error_code=0,error_string=''))) if complete else Future()
        controller=NS(accepted=True,get_result_async=lambda:result)
        hold=NS(commanded=[0.]*6,request=Mock(return_value=done((True,'held'))))
        s=NS(hardware=False,hold=hold,controller=NS(send_goal_async=lambda goal:done(controller)),force_snapshot=Mock(return_value=dict(valid=True,contact=False)),valid=Mock())
        trajectory=RobotTrajectory();trajectory.joint_trajectory.points=[JointTrajectoryPoint(positions=[0.]*6,time_from_start=Duration(sec=k)) for k in (0,1)]
        op=dict(trajectory=trajectory,name='release test',index=0,sensor_event='release',requires_sensor=True)
        return s,NS(publish_feedback=Mock()),dict(operations=[op]),op
    def test_contact_clear_uses_shared_acknowledged_hold(self):
        s,h,r,o=self.fixture()
        with patch.object(operations,'guard'):result=operations.run_motion(s,h,r,o)
        self.assertTrue(result['released']);self.assertFalse(result['contact']);s.hold.request.assert_called_once();s.valid.assert_called_once()
    def test_contact_that_does_not_clear_at_bounded_endpoint_fails(self):
        s,h,r,o=self.fixture(complete=True);s.force_snapshot.return_value=dict(valid=True,contact=True)
        with patch.object(operations,'guard'):
            with self.assertRaisesRegex(RuntimeError,'did not clear'):operations.run_motion(s,h,r,o)
        s.hold.request.assert_not_called()

    def test_external_stop_during_release_hold_is_not_cleared(self):
        s,h,r,o=self.fixture()
        def guarded(*args):
            if s.hold.request.called:raise RuntimeError('Job stopped; remaining operations discarded')
        with patch.object(operations,'guard',side_effect=guarded):
            with self.assertRaisesRegex(RuntimeError,'Job stopped'):operations.run_motion(s,h,r,o)
    def test_contact_before_probe_corridor_aborts(self):
        s,h,r,o=self.fixture();o.update(sensor_event=None,abort_on_contact=True);s.force_snapshot.return_value=dict(valid=True,contact=True)
        with patch.object(operations,'guard'):
            with self.assertRaisesRegex(RuntimeError,'before insertion'):operations.run_motion(s,h,r,o)
        s.hold.request.assert_not_called()

class PreviewQualificationTests(unittest.TestCase):
    def test_unqualified_physical_pickup_preview_never_retains_executable_token(self):
        start=[.1,0.,0.,0.,0.,0.]
        def trajectory(a,b):
            t=RobotTrajectory();t.joint_trajectory.joint_names=list(JOINTS)
            t.joint_trajectory.points=[JointTrajectoryPoint(positions=list(q),velocities=[0.]*6,accelerations=[0.]*6,time_from_start=Duration(sec=k*10)) for k,q in enumerate([a,b])];return t
        top=np.eye(4);top[:3,:3]=np.diag([1.,-1.,-1.]);top[2,3]=.1;bottom=top.copy();bottom[2,3]=.04
        def pose(q):m=top.copy();m[2,3]=q[0];return planning.stamped(m)
        def trace(q,targets,*args):return trajectory(q,[targets[-1].pose.position.z,0.,0.,0.,0.,0.]),[],[]
        s=NS(operation=threading.Lock(),clear_path_preview=Mock(),check_ready=Mock(),plans={},planning_progress=Mock(),workspace={},target_editor=NS(revision=1),model='model',hardware=True,hold=NS(applied=start),actual=dict(zip(JOINTS,start)),limits={n:dict(lower=-2.,upper=2.,velocity=1.,acceleration=3.) for n in JOINTS},root=ET.Element('robot',name='test'),valid=Mock(),force_snapshot=lambda **k:dict(valid=True),get_parameter=lambda name:NS(value='unqualified.json'),grabber_snapshot=lambda **k:dict(grab_configured=True,release_configured=True,grab_pwm_seconds=1.),planning_step=Mock(),route_to_pose=lambda target,q,*args:(None,None,trajectory(q,start)),trace_paths=trace,validate_states=Mock(),scene_digest=lambda:'scene',pose_from_joints=pose,robot_state=lambda q:None,call=lambda *args:NS(error_code=NS(val=1),pose_stamped=[pose(start)]),fk=None,model_changed=False,validation_digest=lambda *args:'digest',preview=Mock(),show_path_preview=Mock(),get_logger=lambda:Mock())
        d=dict(schema_version=2,job_id='unqualified',steps=[dict(step_id='pickup',kind='pickup',pickup=dict(holder='pen_hole_2',calibration_cycles=2,require_contact=True,post_grip_check=True))])
        from pinchy_motion_interfaces.srv import PlanJob
        with patch.object(planning,'pickup_poses',return_value=(top,bottom)),patch.object(planning,'qualify_pickup',side_effect=ValueError('Not physically qualified')):
            response=planning.plan_job(s,PlanJob.Request(job_json=json.dumps(d)),PlanJob.Response())
        self.assertTrue(response.success,response.message);self.assertFalse(response.plan_id);self.assertFalse(s.plans);self.assertFalse(s.active_id)
        self.assertFalse(json.loads(response.steps_report_json)[0]['execution_qualified']);s.preview.publish.assert_called_once()

if __name__=='__main__':unittest.main()
