#!/usr/bin/python3
"""Travel-following lean, curve preservation and saved-file contracts; no motors."""
import copy,math,unittest
import numpy as np
from pinchy_motion.paths import CartesianCurve
from pinchy_motion.pen_tilt import angle,direction
from pinchy_motion.feasibility import axis_frame
from pinchy_motion import point_sets


def circle(count=65,reverse=False):
    phases=np.linspace(0,(-1 if reverse else 1)*2*math.pi,count)
    return [axis_frame([.25+.05*math.cos(a),.05*math.sin(a),.02],[0,0,-1]) for a in phases]


class PenTiltTests(unittest.TestCase):
    def test_barrel_leads_nib_and_reverse_travel_reverses_lean(self):
        a=direction([0,0,1],[1,0,0],10)
        np.testing.assert_allclose(a,[-math.sin(math.radians(10)),0,-math.cos(math.radians(10))],atol=1e-12)
        b=direction([0,0,1],[-1,0,0],10)
        self.assertGreater(b[0],0);self.assertLess(b[2],0)

    def test_zero_default_preserves_original_curve_exactly(self):
        transforms=circle();a=CartesianCurve(transforms,'spline_axis');b=CartesianCurve(transforms,'spline_axis',0.)
        for s in np.linspace(0,a.length,101):np.testing.assert_array_equal(a.evaluate(s,'tool_axis'),b.evaluate(s,'tool_axis'))

    def test_circle_positions_unchanged_angle_constant_and_seam_matches(self):
        for degrees in (5.,15.):
            transforms=circle();base=CartesianCurve(transforms,'spline_axis');tilted=CartesianCurve(transforms,'spline_axis',degrees)
            for s in np.linspace(0,base.length,151):
                a=base.evaluate(s,'tool_axis');b=tilted.evaluate(s,'tool_axis')
                np.testing.assert_array_equal(a[:3,3],b[:3,3])
                self.assertAlmostEqual(a[:3,2]@b[:3,2],math.cos(math.radians(degrees)),places=10)
                np.testing.assert_allclose(b[:3,:3].T@b[:3,:3],np.eye(3),atol=1e-12)
            np.testing.assert_allclose(tilted.evaluate(0,'tool_axis')[:3,2],tilted.evaluate(tilted.length,'tool_axis')[:3,2],atol=1e-12)
        fwd=CartesianCurve(circle(),'spline_axis',10);back=CartesianCurve(circle(reverse=True),'spline_axis',10)
        self.assertLess(fwd.evaluate(0,'tool_axis')[1,2],0);self.assertGreater(back.evaluate(0,'tool_axis')[1,2],0)

    def test_nonuniform_sampling_does_not_define_the_tilt_window(self):
        phases=np.r_[np.linspace(0,.4,25),np.linspace(.45,2*math.pi,90)]
        uneven=[axis_frame([.25+.05*math.cos(a),.05*math.sin(a),.02],[0,0,-1]) for a in phases]
        for transforms in (circle(129),uneven):
            c=CartesianCurve(transforms,'spline_axis',10)
            s=c.length*.37;p=c.evaluate(s,'tool_axis');radial=p[:3,3]-[.25,0,.02]
            tangent=np.array([-radial[1],radial[0],0.]);tangent/=np.linalg.norm(tangent)
            np.testing.assert_allclose(p[:3,2],direction([0,0,1],tangent,10),atol=2e-4)

    def test_curved_surface_tangent_is_projected_into_local_surface(self):
        normal=np.array([1.,0.,0.]);axis=direction(normal,[.3,1.,0.],10)
        self.assertAlmostEqual(axis@normal,-math.cos(math.radians(10)))
        self.assertLess(axis[1],0.)

    def test_sharp_corner_cusp_invalid_angle_and_rotation_modes_reject(self):
        for value in [-1,16,True,float('nan'),float('inf')]:
            with self.assertRaises(ValueError):angle(value)
        with self.assertRaisesRegex(ValueError,'tangent'):direction([0,0,1],[0,0,1],10)
        transforms=[axis_frame(p,[0,0,-1]) for p in ([0,0,0],[.02,0,0],[.02,.02,0])]
        with self.assertRaisesRegex(ValueError,'corners'):CartesianCurve(transforms,'polyline',5)
        reverse=[axis_frame(p,[0,0,-1]) for p in ([0,0,0],[.02,0,0],[0,0,0])]
        with self.assertRaisesRegex(ValueError,'cusp'):CartesianCurve(reverse,'spline_axis',5)
        with self.assertRaisesRegex(ValueError,'pen-direction'):CartesianCurve(circle(),'spline_axis',5).evaluate(0,'full')

    def test_file_roundtrip_and_required_approach_and_mode(self):
        from pinchy_motion.nominal_paths import paper_plane_loop
        original=paper_plane_loop();self.assertEqual(point_sets.normalize(original)['drag_tilt_deg'],0.)
        original['drag_tilt_deg']=5.;normalized=point_sets.normalize(original)
        self.assertEqual(normalized['drag_tilt_deg'],5.);self.assertEqual(point_sets.normalize(normalized),normalized)
        for change in [dict(plan_pen_up_approach=False),dict(orientation_mode='full'),dict(style='visits')]:
            with self.assertRaises(ValueError):point_sets.normalize(dict(original,**change))


if __name__=='__main__':unittest.main()
