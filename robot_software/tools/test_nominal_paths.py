#!/usr/bin/python3
"""Known-surface dry runs: dimensions, normals, stand-off and strict speed intent."""
import math
import unittest
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from pinchy_motion.nominal_paths import dry_run_loop
from pinchy_motion.point_sets import normalize


class NominalPathTests(unittest.TestCase):
    def test_cylinder_loop_spans_two_inches_and_preserves_normal_and_gap(self):
        data=normalize(dry_run_loop());points=data['waypoints'];xyz=np.array([p['xyz'] for p in points]);center=np.array(data['source']['center_m'])
        angle=np.arctan2(xyz[:,1]-center[1],center[0]-xyz[:,0]);u=angle*.04
        self.assertAlmostEqual(np.ptp(u),.0508,places=10);self.assertAlmostEqual(np.ptp(xyz[:,2]),.0508,places=10)
        np.testing.assert_allclose(np.linalg.norm(xyz[:,:2]-center[:2],axis=1),.045,atol=1e-12)
        for p,theta in zip(points,angle):
            direction=Rotation.from_euler('xyz',p['rpy_deg'],degrees=True).as_matrix()[:,2]
            np.testing.assert_allclose(direction,[math.cos(theta),-math.sin(theta),0.],atol=1e-12)
        self.assertTrue(data['enforce_tcp_speed']);self.assertTrue(data['plan_pen_up_approach']);self.assertEqual(data['style'],'spline')
        self.assertFalse(any(p['contact'] for p in points));self.assertEqual(data['tcp_speed_m_s'],.003)

    def test_fast_cylinder_is_larger_faster_and_keeps_the_nominal_object(self):
        from pinchy_motion.nominal_paths import fast_cylinder_loop
        from pinchy_motion.point_sets import read
        data=normalize(fast_cylinder_loop());center=np.array(data['source']['center_m'])
        xyz=np.array([p['xyz'] for p in data['waypoints']]);u=.04*np.arctan2(xyz[:,1]-center[1],center[0]-xyz[:,0])
        self.assertAlmostEqual(np.ptp(u),.0762,places=10);self.assertAlmostEqual(np.ptp(xyz[:,2]),.0762,places=10)
        self.assertAlmostEqual(float((u.max()+u.min())/2),-.04*np.pi/12,places=10)
        self.assertGreater(data['tcp_speed_m_s'],2*dry_run_loop()['tcp_speed_m_s'])
        self.assertEqual(data['source']['nominal_radius_m'],.04);self.assertEqual(data['style'],'spline_axis')
        self.assertTrue(data['enforce_tcp_speed']);self.assertFalse(any(p['contact'] for p in data['waypoints']))
        np.testing.assert_allclose(np.linalg.norm(xyz[:,:2]-center[:2],axis=1),.045,atol=1e-12)
        root=Path(__file__).resolve().parents[1]/'src/pinchy_motion/examples/point_sets'
        saved=read(root/'07_cylinder_continuous_3in_fast.json')
        self.assertEqual(data['source'],saved['source']);self.assertEqual(data['style'],saved['style'])
        for first,last in zip(data['waypoints'],saved['waypoints']):
            np.testing.assert_allclose(first['xyz'],last['xyz'],atol=1e-14,rtol=0.)
            np.testing.assert_allclose(Rotation.from_euler('xyz',first['rpy_deg'],degrees=True).as_matrix(),Rotation.from_euler('xyz',last['rpy_deg'],degrees=True).as_matrix(),atol=1e-14,rtol=0.)

    def test_packaged_files_match_the_qualified_generator_settings_and_poses(self):
        from pinchy_motion.point_sets import read
        root=Path(__file__).resolve().parents[1]/'src/pinchy_motion/examples/point_sets'
        for kind,name in [('cylinder','04_cylinder_continuous_2in.json'),('plane','05_plane_continuous_2in.json'),('quarter_pipe','06_quarter_pipe_continuous_2in.json')]:
            expected=normalize(dry_run_loop(kind));saved=read(root/name)
            for key,value in expected.items():
                if key not in ('notes','waypoints'):self.assertEqual(saved[key],value,(name,key))
            self.assertEqual(len(saved['waypoints']),len(expected['waypoints']))
            for first,last in zip(saved['waypoints'],expected['waypoints']):
                np.testing.assert_allclose(first['xyz'],last['xyz'],atol=1e-14,rtol=0.)
                np.testing.assert_allclose(Rotation.from_euler('xyz',first['rpy_deg'],degrees=True).as_matrix(),
                    Rotation.from_euler('xyz',last['rpy_deg'],degrees=True).as_matrix(),atol=1e-14,rtol=0.)
                self.assertEqual(first['contact'],last['contact'])

    def test_concave_pipe_normal_points_into_wall_not_outside(self):
        data=normalize(dry_run_loop('quarter_pipe'));center=np.array(data['source']['center_m'])
        for p in data['waypoints']:
            radial=np.array(p['xyz'])-center;radial[2]=0
            self.assertAlmostEqual(np.linalg.norm(radial),.095,places=12)
            direction=Rotation.from_euler('xyz',p['rpy_deg'],degrees=True).as_matrix()[:,2]
            np.testing.assert_allclose(direction,radial/.095,atol=1e-12)

    def test_boundary_cases_cover_both_edges_and_height_without_weakening_motion(self):
        from pinchy_motion.nominal_paths import coverage_strokes
        for kind in ('cylinder','plane','quarter_pipe'):
            cases=coverage_strokes(kind);self.assertEqual(len(cases),3)
            for case in cases:
                data=normalize(case);self.assertTrue(data['enforce_tcp_speed']);self.assertTrue(data['plan_pen_up_approach'])
                self.assertEqual(data['tcp_speed_m_s'],.003);self.assertFalse(any(p['contact'] for p in data['waypoints']))
                self.assertEqual(len(data['waypoints']),31)
            low,vertical,high=[np.array([p['xyz'] for p in c['waypoints']]) for c in cases]
            np.testing.assert_allclose(low[:,2],.175);np.testing.assert_allclose(high[:,2],.265)
            self.assertAlmostEqual(np.ptp(vertical[:,2]),.09)
            np.testing.assert_allclose(low[:,:2],high[::-1,:2],atol=1e-14)
            if kind=='cylinder':
                self.assertAlmostEqual(np.degrees(cases[0]['source']['surface_u_interval_m'][0]/.04),-75.)
                self.assertAlmostEqual(np.degrees(cases[0]['source']['surface_u_interval_m'][1]/.04),45.)

    def test_surface_measurement_recovers_generated_normal_and_air_gap(self):
        from pinchy_motion.nominal_paths import surface_pose,surface_measurement
        for kind in ('cylinder','plane','quarter_pipe'):
            for u in (-.0254,0.,.0254):
                p,normal=surface_pose(kind,[.4,.1,.22],u,-.03,.005)
                measured,gap=surface_measurement(kind,[.4,.1,.22],p)
                np.testing.assert_allclose(measured,normal,atol=1e-12);self.assertAlmostEqual(gap,.005,places=12)
        with self.assertRaises(ValueError):surface_measurement('cylinder',[0,0,0],[0,0,0])

    def test_plane_is_upright_and_normal_is_constant(self):
        data=normalize(dry_run_loop('plane'))
        for p in data['waypoints']:
            self.assertAlmostEqual(p['xyz'][0],.355)
            np.testing.assert_allclose(Rotation.from_euler('xyz',p['rpy_deg'],degrees=True).as_matrix()[:,2],[1,0,0],atol=1e-12)

    def test_tabletop_circle_datum_diameter_normal_and_continuous_curve(self):
        from pinchy_motion.nominal_paths import paper_plane_loop,surface_measurement
        from pinchy_motion.paths import CartesianCurve
        from pinchy_motion.feasibility import axis_frame
        from inspect_paper_placement import inspect
        measured=inspect();data=normalize(paper_plane_loop());center=np.array(data['source']['center_m'])
        np.testing.assert_allclose(center,measured['center_m'],atol=1e-6)
        self.assertAlmostEqual(center[0]-measured['front_foot_x_m'],.1397,delta=1e-6)
        xyz=np.array([p['xyz'] for p in data['waypoints']]);np.testing.assert_allclose(np.ptp(xyz,axis=0),[.1,.1,0.],atol=1e-12)
        curve=CartesianCurve([axis_frame(p['xyz'],[0,0,-1]) for p in data['waypoints']],data['style'])
        for distance in np.linspace(0,curve.length,501):
            t=curve.evaluate(distance,'tool_axis');axis,gap=surface_measurement('tabletop',center,t[:3,3])
            np.testing.assert_allclose(t[:3,2],axis,atol=1e-12);self.assertAlmostEqual(gap,-.0006,places=12)
            self.assertLess(abs(np.linalg.norm(t[:2,3]-center[:2])-.05),.0001)
        self.assertEqual(data['tcp_min_speed_m_s'],.004);self.assertEqual(data['tcp_speed_m_s'],.018)
        self.assertFalse(data['source']['saved_limits_qualified']);self.assertFalse(any(p['contact'] for p in data['waypoints']))

    def test_tabletop_square_has_four_exact_sides_and_separate_lifts(self):
        from pinchy_motion.nominal_paths import paper_square_strokes
        from pinchy_motion.paths import CartesianCurve,corner_indices
        from pinchy_motion.feasibility import axis_frame
        sequence=[normalize(p) for p in paper_square_strokes()];self.assertEqual(len(sequence),8)
        sides=sequence[::2];lifts=sequence[1::2]
        for i,(side,lift) in enumerate(zip(sides,lifts)):
            xyz=np.array([p['xyz'] for p in side['waypoints']]);self.assertAlmostEqual(np.linalg.norm(xyz[-1]-xyz[0]),.1,places=12)
            self.assertEqual(side['style'],'polyline');self.assertEqual(side['tcp_min_speed_m_s'],.004)
            transforms=[axis_frame(p,[0,0,-1]) for p in xyz];self.assertFalse(corner_indices(transforms))
            self.assertAlmostEqual(CartesianCurve(transforms).length,.1,places=12)
            np.testing.assert_allclose(lift['waypoints'][0]['xyz'],xyz[-1],atol=1e-12)
            np.testing.assert_allclose(np.array(lift['waypoints'][1]['xyz'])-xyz[-1],[0,0,.01],atol=1e-12)
            np.testing.assert_allclose(sides[(i+1)%4]['waypoints'][0]['xyz'],xyz[-1],atol=1e-12)
            self.assertFalse(lift['plan_pen_up_approach']);self.assertTrue(side['plan_pen_up_approach'])
        vertices=np.array([s['waypoints'][0]['xyz'] for s in sides]);np.testing.assert_allclose(np.ptp(vertices,axis=0),[.1,.1,0.],atol=1e-12)

    def test_packaged_tabletop_files_preserve_requested_settings(self):
        from pinchy_motion.nominal_paths import paper_plane_loop,paper_square_strokes
        from pinchy_motion.point_sets import read
        root=Path(__file__).resolve().parents[1]/'src/pinchy_motion/examples/point_sets'
        expected=[paper_plane_loop()]
        saved=sorted(root.glob('*tabletop*.json'))
        self.assertEqual(len(expected),len(saved))
        for source,path in zip(expected,saved):self.assertEqual(normalize(source),read(path))

    def test_measured_cylinder_dimensions_normals_clearance_and_speed_match(self):
        from pinchy_motion.nominal_paths import measured_cylinder_loop,bounded_cylinder_loop
        from pinchy_motion.point_sets import read
        from pinchy_motion.paths import CartesianCurve
        from pinchy_motion.feasibility import axis_frame
        import yaml
        root=Path(__file__).resolve().parents[1]
        data=normalize(measured_cylinder_loop());old=normalize(bounded_cylinder_loop());source=data['source']
        saved=read(root/'src/pinchy_motion/examples/point_sets/11_measured_cylinder_3_5_16in.json')
        for key in data:
            if key!='waypoints':self.assertEqual(data[key],saved[key])
        for first,last in zip(data['waypoints'],saved['waypoints']):
            np.testing.assert_allclose(first['xyz'],last['xyz'],atol=1e-12)
            np.testing.assert_allclose(Rotation.from_euler('xyz',first['rpy_deg'],degrees=True).as_matrix(),Rotation.from_euler('xyz',last['rpy_deg'],degrees=True).as_matrix(),atol=1e-12)
        for name in ('tcp_min_speed_m_s','tcp_speed_m_s','tcp_acceleration_m_s2','joint_speed_deg_s','joint_acceleration_deg_s2','style','plan_pen_up_approach'):
            self.assertEqual(data[name],old[name])
        self.assertAlmostEqual(source['cylinder_diameter_m'],.0841375)
        self.assertAlmostEqual(source['cylinder_height_m'],.0841375)
        self.assertAlmostEqual(source['platform_height_m'],.03175)
        xyz=np.array([p['xyz'] for p in data['waypoints']]);center=np.array(source['center_m']);radius=source['nominal_radius_m']
        u=radius*np.unwrap(np.arctan2(xyz[:,1]-center[1],center[0]-xyz[:,0]))
        np.testing.assert_allclose([np.ptp(u),np.ptp(xyz[:,2])],[.0762,.0762],atol=1e-12)
        bottom=source['table_z_m']+source['platform_height_m'];top=bottom+source['cylinder_height_m']
        self.assertAlmostEqual(xyz[:,2].min()-bottom,.00396875+source['vertical_offset_m'])
        self.assertAlmostEqual(top-xyz[:,2].max(),.00396875-source['vertical_offset_m'])
        original=normalize(measured_cylinder_loop(vertical_offset_m=0.))
        original_xyz=np.array([p['xyz'] for p in original['waypoints']])
        np.testing.assert_allclose(xyz-original_xyz,np.tile([0.,0.,.0254],(len(xyz),1)),atol=1e-12)
        self.assertFalse(source['centered_on_physical_cylinder'])
        self.assertFalse(any(p['contact'] for p in data['waypoints']))
        transforms=[axis_frame(p['xyz'],Rotation.from_euler('xyz',p['rpy_deg'],degrees=True).as_matrix()[:,2]) for p in data['waypoints']]
        curve=CartesianCurve(transforms,data['style'])
        for distance in np.linspace(0,curve.length,501):
            pose=curve.evaluate(distance,'tool_axis');radial=pose[:2,3]-center[:2]
            self.assertAlmostEqual(np.linalg.norm(radial)-radius,.005,delta=.0001)
            self.assertGreater(np.dot(pose[:3,2],np.r_[-radial/np.linalg.norm(radial),0]),.99999)
        scene=yaml.safe_load((root/'src/pinchy_moveit_config/config'/source['scene']).read_text())
        cylinder=next(o for o in scene['objects'] if o['id']=='measured_cylinder')
        self.assertEqual(cylinder['center'],source['center_m']);self.assertEqual(cylinder['radius'],radius)
        self.assertEqual(cylinder['height'],source['cylinder_height_m'])

    def test_front_cylinder_circle_is_centered_60mm_with_matching_job_and_scene(self):
        import json,yaml
        from pinchy_motion.nominal_paths import front_cylinder_loop
        from pinchy_motion.point_sets import read
        root=Path(__file__).resolve().parents[1];data=normalize(front_cylinder_loop());source=data['source']
        saved=read(root/'src/pinchy_motion/examples/point_sets/12_front_cylinder_circle_60mm.json')
        self.assertEqual(source,saved['source']);self.assertEqual(data['name'],saved['name'])
        self.assertEqual(source['center_m'][:2],[.4,0.]);self.assertEqual(source['surface_u_center_m'],0.)
        center=np.array(source['center_m']);radius=source['nominal_radius_m']
        xyz=np.array([p['xyz'] for p in saved['waypoints']]);u=radius*np.arctan2(xyz[:,1],center[0]-xyz[:,0]);v=xyz[:,2]-source['trace_center_z_m']
        np.testing.assert_allclose(u*u+v*v,.03**2,atol=1e-12)
        np.testing.assert_allclose([np.ptp(u),np.ptp(v)],[.06,.06],atol=1e-12)
        np.testing.assert_allclose([u.min()+u.max(),v.min()+v.max()],[0.,0.],atol=1e-12)
        self.assertAlmostEqual(xyz[:,2].min()-(center[2]-source['cylinder_height_m']/2),.01206875+.0254)
        self.assertEqual(source['vertical_offset_m'],.0254)
        self.assertFalse(source['centered_on_physical_cylinder'])
        for p in saved['waypoints']:
            radial=np.r_[np.array(p['xyz'][:2])-center[:2],0.];norm=np.linalg.norm(radial)
            self.assertAlmostEqual(norm-radius,.005)
            np.testing.assert_allclose(Rotation.from_euler('xyz',p['rpy_deg'],degrees=True).as_matrix()[:,2],-radial/norm,atol=1e-12)
            self.assertFalse(p['contact'])
        self.assertEqual(saved['tcp_min_speed_m_s'],.004);self.assertEqual(saved['tcp_speed_m_s'],.018)
        self.assertEqual(saved['tcp_acceleration_m_s2'],.08)
        scene=yaml.safe_load((root/'src/pinchy_moveit_config/config'/source['scene']).read_text())
        cylinder=next(o for o in scene['objects'] if o['id']=='measured_cylinder');self.assertEqual(cylinder['center'],source['center_m'])
        job=json.loads((root/'src/pinchy_jobs/examples/03_front_cylinder_circle_60mm.json').read_text())
        self.assertEqual(len(job['steps']),1);self.assertEqual(job['steps'][0]['point_set'],json.loads((root/'src/pinchy_motion/examples/point_sets/12_front_cylinder_circle_60mm.json').read_text()))


if __name__=='__main__':unittest.main(verbosity=2)
