#!/usr/bin/python3
"""Shared MoveIt/IK/controller checks for optional drag tilt; mock only."""
import copy,json,math,unittest
import numpy as np
from scipy.spatial.transform import Rotation
from pinchy_motion_interfaces.srv import PlanPath
from test_cartesian import CartesianFixture


class PenTiltSystem(CartesianFixture,unittest.TestCase):
    def test_tilted_trace_previews_and_executes_through_existing_controller(self):
        first=self.target([.1,-.25,.5,-.25,.4,.4])
        points=[]
        for offset in (0.,.005,.01,.015):
            point=copy.deepcopy(first);point.pose.position.y+=offset;points.append(point)
        request=PlanPath.Request(waypoints=points,orientation_mode='tool_axis',style='spline_axis',
            plan_pen_up_approach=True,drag_tilt_deg=3.,tcp_speed=.003,tcp_acceleration=.02,enforce_tcp_speed=True)
        plan=self.service(PlanPath,'/pinchy_motion/plan_path',request,seconds=440)
        self.assertTrue(plan.success,plan.message)
        a=first.pose.orientation;b=plan.resolved_target.pose.orientation
        original=Rotation.from_quat([a.x,a.y,a.z,a.w]).as_matrix()[:,2]
        tilted=Rotation.from_quat([b.x,b.y,b.z,b.w]).as_matrix()[:,2]
        self.assertAlmostEqual(original@tilted,math.cos(math.radians(3)),delta=.0001)
        self.assertAlmostEqual(plan.resolved_target.pose.position.y,points[-1].pose.position.y,delta=.0002)
        self.assertGreater(plan.modeled_cruise_min_speed,.00285);self.assertLess(plan.modeled_cruise_max_speed,.00315)
        result=self.execute(plan);self.assertTrue(result.result.success,result.result.message)
        (self.folder/'tilt_report.json').write_text(json.dumps(dict(drag_tilt_deg=3.,preview_success=plan.success,
            execution_success=result.result.success,physical_motors_moved=False,duration_s=plan.duration,
            modeled_cruise_min_m_s=plan.modeled_cruise_min_speed,modeled_cruise_max_m_s=plan.modeled_cruise_max_speed),indent=2)+'\n')

    def test_tilt_without_approach_or_with_invalid_mode_rejects(self):
        point=self.target([.1,-.25,.5,-.25,.4,.4]);other=copy.deepcopy(point);other.pose.position.y+=.01
        for mode,approach in [('tool_axis',False),('full',True),('position',True)]:
            request=PlanPath.Request(waypoints=[point,other],orientation_mode=mode,style='spline_axis',
                plan_pen_up_approach=approach,drag_tilt_deg=5.)
            plan=self.service(PlanPath,'/pinchy_motion/plan_path',request)
            self.assertFalse(plan.success);self.assertFalse(plan.plan_id);self.assertIn('Drag tilt',plan.message)


def load_tests(loader,tests,pattern):
    return unittest.TestSuite(PenTiltSystem(name) for name in (
        'test_tilted_trace_previews_and_executes_through_existing_controller',
        'test_tilt_without_approach_or_with_invalid_mode_rejects'))


if __name__=='__main__':unittest.main(verbosity=2)
