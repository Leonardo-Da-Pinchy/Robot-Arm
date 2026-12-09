import json,math,sys,unittest
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src/pinchy_motion'))
from pinchy_motion import platform_setup as ps
from pinchy_motion.drawing_surfaces import PATCHES,normalize_setup,surface_point
from pinchy_motion import point_sets

SETUP=normalize_setup(dict(schema_version=1,robot_id='pinchy-1',platform=dict(top_center_m=[.2788,0.,.0295],yaw_deg=0.,verified=False,source='test'),
    mounted=dict(object='plane_45_deg',seating_yaw_deg=0),enabled_patches=['plane_45_deg.slope']))
def pose(x,y,z,yaw):
    t=np.eye(4);t[:3,:3]=Rotation.from_euler('z',yaw,degrees=True).as_matrix();t[:3,3]=[x,y,z];return t

class PlatformSetupTests(unittest.TestCase):
    def test_snapshot_is_median_position_and_wrapped_mean_yaw(self):
        samples=[pose(.28+d,.01,.03,179.5 if i%2 else -179.5) for i,d in enumerate([0,.0002,-.0002,.0001,-.0001,.05])]
        xyz,yaw,spread,yaw_spread=ps.average_pose(samples)
        self.assertAlmostEqual(xyz[0],.28,places=3);self.assertAlmostEqual(abs(yaw),180.,delta=.01);self.assertGreater(spread,.04);self.assertLess(yaw_spread,1.)
        with self.assertRaises(ValueError):ps.average_pose(samples[:3])
        tilted=pose(.28,0,.03,0);tilted[:3,:3]=Rotation.from_euler('x',10,degrees=True).as_matrix()
        with self.assertRaises(ValueError):ps.average_pose([tilted]*6)
    def test_selecting_an_object_enables_only_its_faces_and_keeps_or_replaces_the_pose(self):
        kept=ps.updated_setup(SETUP,'cube',90);self.assertEqual(kept['platform'],SETUP['platform']);self.assertEqual(kept['mounted'],dict(object='cube',seating_yaw_deg=90))
        self.assertTrue(kept['enabled_patches']);self.assertTrue(all(PATCHES[p]['object']=='cube' for p in kept['enabled_patches']))
        moved=ps.updated_setup(SETUP,'cylinder',0,[.3,.02,.031],12.5,'camera');self.assertEqual(moved['platform']['top_center_m'],[.3,.02,.031]);self.assertFalse(moved['platform']['verified'])
        with self.assertRaises(ValueError):ps.updated_setup(SETUP,'teapot',0)
    def test_every_shape_fits_every_patch_and_maps_to_a_valid_pen_up_point_set(self):
        for patch_id,patch in PATCHES.items():
            setup=ps.updated_setup(SETUP,patch['object'],0,[.29,.01,.03],20.,'test')
            for shape in ps.SHAPES:
                uv=ps.shape_points(patch_id,shape);data=ps.stroke_point_set(setup,patch_id,uv,'t');normal=point_sets.normalize(data)
                self.assertEqual(len(normal['waypoints']),len(uv));self.assertFalse(any(w['contact'] for w in normal['waypoints']));self.assertTrue(normal['plan_pen_up_approach'])
                for (u,v),w in zip(uv,data['waypoints']):
                    point,n=surface_point(setup,patch_id,u,v)
                    np.testing.assert_allclose(np.array(w['xyz'])-point,n*.005,atol=1e-9);np.testing.assert_allclose(w['direction'],-n,atol=1e-9)
    def test_points_follow_the_platform_pose(self):
        a=ps.stroke_point_set(ps.updated_setup(SETUP,'cube',0,[.28,0.,.03],0.,'a'),'cube.top',[[0,0],[10,0]],'a')
        b=ps.stroke_point_set(ps.updated_setup(SETUP,'cube',0,[.30,.01,.03],90.,'b'),'cube.top',[[0,0],[10,0]],'b')
        np.testing.assert_allclose(np.array(b['waypoints'][0]['xyz'])-a['waypoints'][0]['xyz'],[.02,.01,0],atol=1e-9)
        da=np.subtract(a['waypoints'][1]['xyz'],a['waypoints'][0]['xyz']);db=np.subtract(b['waypoints'][1]['xyz'],b['waypoints'][0]['xyz'])
        np.testing.assert_allclose(db,Rotation.from_euler('z',90,degrees=True).apply(da),atol=1e-9)
    def test_point_files_json_and_plain_lines(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            a=Path(d)/'a.json';a.write_text(json.dumps(dict(points_mm=[[0,0],[5,5]])));b=Path(d)/'b.txt';b.write_text('# u v\n0, 0\n5 5\n')
            self.assertEqual(ps.load_points(a),[[0.,0.],[5.,5.]]);self.assertEqual(ps.load_points(b),[[0.,0.],[5.,5.]])
            c=Path(d)/'c.json';c.write_text('[[1,2]]')
            with self.assertRaises(ValueError):ps.load_points(c)
        with self.assertRaises(ValueError):ps.stroke_point_set(SETUP,'plane_45_deg.slope',[[0,0],[999,0]],'outside')

if __name__=='__main__':unittest.main()
