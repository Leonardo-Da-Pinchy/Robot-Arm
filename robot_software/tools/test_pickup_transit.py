#!/usr/bin/python3
"""Pickup transit geometry, interpolation and stop-boundary regressions; no hardware."""
import copy,json,math,unittest,xml.etree.ElementTree as ET
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import numpy as np
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from pinchy_bringup.control_contract import JOINTS
from pinchy_motion import pickup_transit as pt
from pinchy_motion.geometry import sampled_positions,segment_coefficients,prepare_trajectory
from pinchy_motion.pickup import normalize_pickup
from pinchy_motion.ik import BoundedIK

def limits():return {n:dict(lower=-3.5,upper=3.5,velocity=1.6,acceleration=6.9) for n in JOINTS}
def server():return NS(limits=limits(),valid=Mock(),validate_states=Mock(),stop_requested=False,model_changed=False)

class PickupTransitTests(unittest.TestCase):
    def test_aggregate_preview_budget_does_not_expand_controller_goal_budget(self):
        t=RobotTrajectory();t.joint_trajectory.joint_names=list(JOINTS)
        t.joint_trajectory.points=[JointTrajectoryPoint(positions=[0.]*6,velocities=[0.]*6,accelerations=[0.]*6,time_from_start=Duration(sec=k//1000,nanosec=(k%1000)*1000000)) for k in range(3001)]
        with self.assertRaisesRegex(ValueError,'3000 timed points'):prepare_trajectory(t,limits())
        self.assertEqual(len(prepare_trajectory(t,limits(),rescale=False,max_points=12000).joint_trajectory.points),3001)
        t.joint_trajectory.points[1500].positions=[10.]*6
        with self.assertRaisesRegex(ValueError,'bounds'):prepare_trajectory(t,limits(),rescale=False,max_points=12000)
    def test_long_aggregate_does_not_expand_individual_motion_duration(self):
        t=RobotTrajectory();t.joint_trajectory.joint_names=list(JOINTS)
        t.joint_trajectory.points=[JointTrajectoryPoint(positions=[0.]*6,velocities=[0.]*6,accelerations=[0.]*6,time_from_start=Duration(sec=k)) for k in (0,150)]
        with self.assertRaisesRegex(ValueError,'duration'):prepare_trajectory(t,limits(),rescale=False)
        self.assertEqual(len(prepare_trajectory(t,limits(),rescale=False,max_duration=300.).joint_trajectory.points),2)
    def test_joint_line_is_one_geometric_line_with_zero_stop_derivatives(self):
        s=server();a=[.1,-.2,.3,0,math.radians(199),.1];b=[-.1,.2,.1,0,math.radians(-199),0.]
        t=pt.joint_line(s,a,b);self.assertEqual(len(t.joint_trajectory.points),2)
        samples=np.array(list(sampled_positions(t)));delta=np.array(b)-a
        for q in samples:
            progress=(q[4]-a[4])/delta[4];np.testing.assert_allclose(q,np.array(a)+delta*progress,atol=1e-9)
        self.assertGreater(max(samples[:,4])-min(samples[:,4]),6.)  # no modulo shortcut
        for p in t.joint_trajectory.points:self.assertTrue(all(v==0 for v in [*p.velocities,*p.accelerations]))
        s.validate_states.assert_called_once()
    def test_joint_line_rejects_a_collision_between_valid_endpoints(self):
        s=server();s.validate_states.side_effect=ValueError('collision inside line')
        with self.assertRaisesRegex(ValueError,'collision'):pt.joint_line(s,[0.]*6,[.2]*6)
    def test_moveit_nonzero_endpoint_acceleration_becomes_a_checked_stop(self):
        t=RobotTrajectory();t.joint_trajectory.joint_names=list(JOINTS)
        t.joint_trajectory.points=[JointTrajectoryPoint(positions=[k*.1]*6,velocities=[0.]*6,accelerations=[.02]*6,time_from_start=Duration(sec=k*3)) for k in (0,1)]
        fixed=pt.stopped_transit(t,limits())
        for p in fixed.joint_trajectory.points:self.assertEqual(list(p.accelerations),[0.]*6);self.assertEqual(list(p.velocities),[0.]*6)
        self.assertEqual(list(t.joint_trajectory.points[0].accelerations),[.02]*6)
        self.assertEqual(fixed.joint_trajectory.points[-1].positions,t.joint_trajectory.points[-1].positions)
        list(sampled_positions(fixed))
    def test_already_at_approach_single_point_becomes_stationary_hold(self):
        t=RobotTrajectory();t.joint_trajectory.joint_names=list(JOINTS);t.joint_trajectory.points=[JointTrajectoryPoint(positions=[0.]*6)]
        fixed=pt.stopped_transit(t,limits());self.assertEqual(len(fixed.joint_trajectory.points),2)
        for p in fixed.joint_trajectory.points:self.assertEqual(list(p.accelerations),[0.]*6)
    def geometry_server(self):
        s=server();s.root=ET.parse(pt.ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot();data=json.loads((pt.ROOT/'calibration/arm.json').read_text())
        s.limits={n:dict(lower=data['joints'][n]['min_radians'],upper=data['joints'][n]['max_radians'],velocity=1.6,acceleration=6.9) for n in JOINTS};s.ik_solver=BoundedIK(s.root,s.limits)
        s.hardware=False;s.get_parameter=lambda name:NS(value=str(pt.ROOT/'calibration/table_plane.json'))
        return s
    def test_nominal_staging_is_horizontal_above_rack_with_exact_roll_zero(self):
        s=self.geometry_server();q,pose=pt.staging(s,normalize_pickup(dict(use_staging=True)))
        self.assertEqual(q[4],0.);self.assertLess(abs(pose[2,2]),1e-6);self.assertGreater(pose[2,3]-pt.table_z(s),.28)
        self.assertAlmostEqual(pose[0,3],.0198353,places=6);self.assertAlmostEqual(pose[1,3],.1982,places=6)
    def test_nonzero_staging_roll_or_nonfinite_settings_reject(self):
        for settings in [dict(staging_joint_deg=[0,0,0,0,1,0]),dict(clearance_height_m=float('nan')),dict(staging_joint_deg=[0]*5)]:
            with self.assertRaises(ValueError):normalize_pickup(settings)
    def test_lift_keeps_xy_and_orientation_and_never_lowers_high_tip(self):
        s=server()
        def evaluate(q):
            m=np.eye(4);m[:3,:3]=[[0,0,1],[1,0,0],[0,1,0]];m[:3,3]=[.3,.1,q[0]];return m,None,None
        s.ik_solver=NS(evaluate=evaluate)
        t=pt.joint_line(s,[.1,0,0,0,0,0],[.28,0,0,0,0,0]);s.trace_paths=Mock(return_value=(t,[],[]));settings=normalize_pickup(dict(use_staging=True))
        with patch.object(pt,'table_z',return_value=0.):
            legs=pt.departure(s,[.1,0,0,0,0,0],settings,evaluate([.3])[0]);self.assertEqual(len(legs),1)
            target=s.trace_paths.call_args.args[1][0];self.assertAlmostEqual(target.pose.position.x,.3);self.assertAlmostEqual(target.pose.position.y,.1);self.assertAlmostEqual(target.pose.position.z,.28)
            self.assertEqual(s.trace_paths.call_args.args[2],'full')
            s.trace_paths.reset_mock();self.assertFalse(pt.departure(s,[.4,0,0,0,0,0],settings,evaluate([.3])[0]));s.trace_paths.assert_not_called()
    def test_leveling_uses_fixed_tip_cartesian_transit_after_clearance(self):
        from scipy.spatial.transform import Rotation
        s=server()
        def evaluate(q):
            t=np.eye(4);t[:3,3]=[.3,.1,.3];t[:3,:3]=Rotation.from_euler('y',q[1]).as_matrix();return t,None,None
        s.ik_solver=NS(evaluate=evaluate);start=[0.]*6;goal=[0.,math.pi/2,0,0,0,0]
        s.solve_ik=Mock(return_value=goal);s.pose_from_joints=lambda q:q;s.plan_transit=Mock(return_value=pt.joint_line(s,start,goal));s.trace_paths=Mock()
        with patch.object(pt,'table_z',return_value=0.):legs=pt.departure(s,start,normalize_pickup(dict(use_staging=True)),evaluate(goal)[0])
        self.assertEqual(legs[0][0],'level pen at clearance');self.assertEqual(s.plan_transit.call_args.args[-1],'cartesian');s.trace_paths.assert_not_called()

if __name__=='__main__':unittest.main()
