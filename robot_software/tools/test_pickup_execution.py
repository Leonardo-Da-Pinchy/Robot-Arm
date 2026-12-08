#!/usr/bin/python3
"""Pickup branch ordering and stop behavior; all controller/PWM clients fake."""
import copy,hashlib,json,tempfile,time,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import numpy as np
from rclpy.task import Future
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from pinchy_motion.job_operations import run_operations,reverse_trajectory,reverse_prefix,guard,awaited
from pinchy_motion.pickup import qualified
from pinchy_bringup.control_contract import JOINTS


def done(value):f=Future();f.set_result(value);return f

class PickupExecutionTests(unittest.TestCase):
    def setUp(self):
        from pinchy_motion import rack_teaching
        temporary=tempfile.TemporaryDirectory();self.addCleanup(temporary.cleanup)
        teaching=patch.object(rack_teaching,'PATH',Path(temporary.name)/'rack.json');teaching.start();self.addCleanup(teaching.stop)

    def fixture(self):
        handle=NS(is_cancel_requested=False,publish_feedback=Mock());record=dict(model='model',scene='scene',target_revision=1,job=dict(job_id='test'),operations=[dict(kind='motion',name='Insert',step_id='pickup',step_index=0,pickup_id='pickup',force_stop=True,trajectory=RobotTrajectory()),dict(kind='grabber',name='Grip',step_id='pickup',step_index=0,command='grab'),dict(kind='motion',name='Retract',step_id='pickup',step_index=0,pickup_id='pickup',retract=True,descent_trajectory=RobotTrajectory(),trajectory=RobotTrajectory())])
        server=NS(stop_requested=False,model_changed=False,model='model',target_editor=NS(revision=1),hardware=False,job_state={},stage='',check_ready=Mock(),scene_digest=lambda:'scene',force_snapshot=lambda required=False:dict(valid=True),grabber_at=time.monotonic()+100.)
        server.get_logger=lambda:NS(info=Mock());server.grabber_snapshot=lambda required=False:dict(last_command='grab',grab_pending=False,moving=False)
        server.job_grabber=NS(service_is_ready=lambda:True,call_async=Mock(return_value=done(NS(success=True,message='done',pwm_enabled=False,pulse_us=1800))))
        return server,handle,record
    def test_contact_branch_is_validated_before_grip_and_used_for_extraction(self):
        server,handle,record=self.fixture();branch=RobotTrajectory();events=[]
        def motion(s,h,r,op):events.append(op['name']);return dict(contact=True,held=[0.]*6) if op['name']=='Insert' else None
        def reverse(*args):events.append('Validate return');return branch
        def grip(request):events.append('Grip command');return done(NS(success=True,message='done',pwm_enabled=False,pulse_us=1800))
        server.job_grabber.call_async=grip
        with patch('pinchy_motion.job_operations.run_motion',side_effect=motion),patch('pinchy_motion.job_operations.reverse_prefix',side_effect=reverse):run_operations(server,handle,record)
        self.assertEqual(events,['Insert','Validate return','Grip command','Retract']);self.assertEqual(server.job_state['state'],'completed')
    def test_invalid_stop_branch_never_sends_grip(self):
        server,handle,record=self.fixture()
        with patch('pinchy_motion.job_operations.run_motion',return_value=dict(contact=True,held=[0.]*6)),patch('pinchy_motion.job_operations.reverse_prefix',side_effect=ValueError('off insertion line')):
            with self.assertRaisesRegex(ValueError,'off insertion'):run_operations(server,handle,record)
        server.job_grabber.call_async.assert_not_called()
    def test_stop_discards_all_pending_actions(self):
        server,handle,record=self.fixture();server.stop_requested=True
        with self.assertRaisesRegex(RuntimeError,'discarded'):run_operations(server,handle,record)
        server.job_grabber.call_async.assert_not_called()
    def test_scene_change_between_operations_never_grips(self):
        server,handle,record=self.fixture();server.scene_digest=lambda:'changed'
        with self.assertRaisesRegex(RuntimeError,'scene changed'):run_operations(server,handle,record)
        server.job_grabber.call_async.assert_not_called()
    def test_sensor_fault_during_goal_acceptance_does_not_wait_for_dispatch_timeout(self):
        server,handle,record=self.fixture();server.force_snapshot=Mock(side_effect=RuntimeError('sensor stale'))
        with self.assertRaisesRegex(RuntimeError,'sensor stale'):awaited(server,Future(),handle,record,required_sensor=True)

    def test_supervised_preview_rejects_monitor_or_calibration_replacement(self):
        from pinchy_force.feedback import sensor_identity
        server,handle,record=self.fixture()
        sample=dict(valid=True,session_id='sensor',profile_id='profile',calibration_id='curve',hardware=False)
        record['force_reference']=sensor_identity(sample)
        server.force_snapshot=lambda required=False:sample
        guard(server,handle,record,True)
        for key in ('session_id','profile_id','calibration_id'):
            original=sample[key];sample[key]='changed'
            with self.assertRaisesRegex(RuntimeError,'changed since preview'):guard(server,handle,record,True)
            sample[key]=original
        server.job_grabber.call_async.assert_not_called()

    def test_exact_reversal_preserves_branch_and_spline_derivatives(self):
        t=RobotTrajectory();t.joint_trajectory.joint_names=list(JOINTS)
        for k in range(3):t.joint_trajectory.points.append(JointTrajectoryPoint(positions=[k*.001]*6,velocities=[k*.002]*6,accelerations=[k*.003]*6,time_from_start=Duration(sec=k)))
        r=reverse_trajectory(t)
        self.assertEqual(r.joint_trajectory.points[0].positions,t.joint_trajectory.points[-1].positions)
        self.assertEqual(list(r.joint_trajectory.points[0].velocities),[-x for x in t.joint_trajectory.points[-1].velocities]);self.assertEqual(reverse_trajectory(r),t)
    def test_partial_return_starts_at_hold_and_checks_the_same_line(self):
        t=RobotTrajectory();t.joint_trajectory.joint_names=list(JOINTS)
        for z in [.1,.05]:t.joint_trajectory.points.append(JointTrajectoryPoint(positions=[z,0.,0.,0.,0.,0.]))
        returned=reverse_trajectory(t)
        def fk(q):
            pose=np.eye(4);pose[:3,3]=[q[1],0.,q[0]];return pose,None,None
        server=NS(ik_solver=NS(evaluate=fk),pose_from_joints=lambda q:q,trace_paths=Mock(return_value=(returned,[],[])),validate_states=Mock())
        held=[.08,0.,0.,0.,0.,0.];self.assertIs(reverse_prefix(server,t,held),returned)
        self.assertEqual(server.trace_paths.call_args.args[0],held);server.validate_states.assert_called_once()
        held[1]=.001
        with self.assertRaisesRegex(RuntimeError,'outside'):reverse_prefix(server,t,held)

    def test_partial_return_rejects_an_unexpected_exit_configuration(self):
        t=RobotTrajectory();t.joint_trajectory.joint_names=list(JOINTS)
        for z in [.1,.05]:t.joint_trajectory.points.append(JointTrajectoryPoint(positions=[z,0.,0.,0.,0.,0.]))
        returned=copy.deepcopy(t);returned.joint_trajectory.points[-1].positions=[.11,0.,0.,0.,0.,0.]
        def fk(q):
            pose=np.eye(4);pose[2,3]=q[0];return pose,None,None
        server=NS(ik_solver=NS(evaluate=fk),pose_from_joints=lambda q:q,trace_paths=lambda *args:(returned,[],[]),validate_states=Mock())
        with self.assertRaisesRegex(RuntimeError,'configuration'):reverse_prefix(server,t,[.08,0.,0.,0.,0.,0.])
        server.validate_states.assert_not_called()

    def test_physical_qualification_is_model_bound_and_not_job_owned(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'pickup.json';data=dict(schema_version=1,hardware_qualified=True,empty_and_loaded_collision_states_verified=True,model_sha256=hashlib.sha256(b'model').hexdigest(),contact_stop_distance_verified=True,maximum_insertion_m=.06,maximum_speed_m_s=.002)
            path.write_text(json.dumps(data));settings=dict(stop_on_contact=True,insertion_m=.06,speed_m_s=.002)
            self.assertTrue(qualified(path,'model',settings,dict(hardware_qualified=True)))
            for model,force in [('changed',True),('model',False)]:
                with self.assertRaises(ValueError):qualified(path,model,settings,dict(hardware_qualified=force))
            data['hardware_qualified']=False;path.write_text(json.dumps(data))
            with self.assertRaises(ValueError):qualified(path,'model',settings,dict(hardware_qualified=True))

if __name__=='__main__':unittest.main()
