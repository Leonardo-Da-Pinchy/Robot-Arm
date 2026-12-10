#!/usr/bin/env python3
"""Face-corner touch-off: physical corners, level rigid fit, and the camera correction."""
import copy,json,math,sys,tempfile,unittest
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/pinchy_motion'))
from pinchy_motion import face_touch_off as touch
from pinchy_motion.drawing_surfaces import read_setup,surface_point


def setup():
    s=read_setup(ROOT/'calibration/drawing_setup.json');s['platform'].pop('tilt_deg',None);return s   # the level model, whatever is saved


def moved(data,dx,dy,dz,dyaw):
    data=copy.deepcopy(data);c=data['platform']['top_center_m']
    data['platform']['top_center_m']=[c[0]+dx,c[1]+dy,c[2]+dz];data['platform']['yaw_deg']+=dyaw;return data


class TouchOff(unittest.TestCase):
    def test_slope_corners_come_from_the_mesh_and_surround_the_patch(self):
        uv=touch.corner_uv('plane_45_deg.slope')
        self.assertTrue(np.allclose(uv,[[-35,-42.43],[35,-42.43],[35,42.43],[-35,42.43]],atol=.01))
        self.assertTrue(np.allclose(touch.corner_uv('cube.front'),[[-30,-30],[30,-30],[30,30],[-30,30]],atol=.01))
        with self.assertRaisesRegex(ValueError,'curved'):touch.corner_uv('cylinder.side')

    def test_corners_lie_on_the_face(self):
        s=setup();corners=touch.modeled_corners(s,'plane_45_deg.slope')
        point,normal=surface_point(s,'plane_45_deg.slope',0.,0.)
        self.assertLess(np.max(np.abs((corners-point)@normal)),1e-9)
        self.assertAlmostEqual(np.linalg.norm(corners[1]-corners[0]),.070,places=5)

    def test_fit_recovers_a_shifted_turned_platform(self):
        s=setup();truth=moved(s,.006,-.004,.0015,2.5)
        modeled=touch.modeled_corners(s,'plane_45_deg.slope');touched=touch.modeled_corners(truth,'plane_45_deg.slope')
        centre,yaw,residuals,summary=touch.fit_platform(s,modeled,touched)
        self.assertTrue(np.allclose(centre,truth['platform']['top_center_m'],atol=1e-9));self.assertAlmostEqual(yaw,truth['platform']['yaw_deg'],places=7)
        self.assertLess(max(residuals),1e-9)
        noisy=touched+np.array([[.001,0,0],[0,-.001,0],[0,0,.001],[-.0005,.0005,0]])
        centre,yaw,residuals,_=touch.fit_platform(s,modeled,noisy)
        self.assertLess(np.linalg.norm(np.subtract(centre,truth['platform']['top_center_m'])),.001);self.assertLess(max(residuals),.0015)
        with self.assertRaises(ValueError):touch.fit_platform(s,modeled[:2],touched[:2])

    def test_fit_recovers_a_tilted_face(self):
        s=setup();truth=moved(s,.004,.002,-.003,1.);truth['platform']['tilt_deg']=[2.,-3.5,0.]
        modeled=touch.modeled_corners(s,'plane_45_deg.slope');touched=touch.modeled_corners(truth,'plane_45_deg.slope')
        centre,yaw,residuals,summary=touch.fit_platform(s,modeled,touched,tilt=True)
        self.assertLess(max(abs(v) for v in summary['normal_residuals_m']),1e-6)   # the face plane is matched exactly
        self.assertLess(max(residuals),.001)
        from pinchy_motion.platform_setup import updated_setup
        new=updated_setup(s,'plane_45_deg',0,centre,yaw,'test',summary['tilt_deg'])
        again=touch.modeled_corners(new,'plane_45_deg.slope');point,normal=surface_point(new,'plane_45_deg.slope',0.,0.)
        self.assertLess(np.max(np.abs((touched-point)@normal)),1e-6);self.assertLess(np.max(np.linalg.norm(again-touched,axis=1)),.001)
        level=touch.fit_platform(s,modeled,touched,tilt=False)
        self.assertGreater(max(abs(v) for v in level[3]['normal_residuals_m']),.001)   # a level fit cannot follow it

    def test_december_9_slope_corners_fit_within_a_millimetre_along_the_normal(self):
        # Pen touch-off 05:33 (commanded tips): the level fit left -4.9..+3.1 mm along the face normal.
        touched=np.array([[.363551,.037427,.051581],[.359640,-.042634,.053496],[.412264,-.039609,.111989],[.409012,.034036,.108071]])
        s=setup();modeled=touch.modeled_corners(s,'plane_45_deg.slope')
        level=touch.fit_platform(s,modeled,touched)[3]['normal_residuals_m']
        _,_,_,summary=touch.fit_platform(s,modeled,touched,tilt=True)
        self.assertGreater(max(abs(v) for v in level),.0035)
        self.assertLess(max(abs(v) for v in summary['normal_residuals_m']),.0012);self.assertTrue(3.<summary['tilt_angle_deg']<7.)

    def test_default_fit_keeps_the_45_degree_face_centred_on_the_touched_corners(self):
        # Owner, December 9: the model is right, the touched corners are off; keep the face at 45 degrees.
        touched=np.array([[.363551,.037427,.051581],[.359640,-.042634,.053496],[.412264,-.039609,.111989],[.409012,.034036,.108071]])
        s=setup();modeled=touch.modeled_corners(s,'plane_45_deg.slope')
        centre,yaw,_,summary=touch.fit_platform(s,modeled,touched)
        self.assertIsNone(summary['tilt_deg'])
        from pinchy_motion.platform_setup import updated_setup
        new=updated_setup(s,'plane_45_deg',0,centre,yaw,'test',summary['tilt_deg']);self.assertNotIn('tilt_deg',new['platform'])
        point,normal=surface_point(new,'plane_45_deg.slope',0.,0.)
        self.assertAlmostEqual(math.degrees(math.acos(abs(normal[2]))),45.,places=3)          # still the 45 degree face
        self.assertLess(abs(float(np.mean((touched-point)@normal))),1e-6)                     # through the touched mean
        self.assertLess(np.linalg.norm(touched.mean(0)-np.mean(summary['fitted_corners_m'],0)),1e-9)

    def test_wild_tilt_is_refused_and_camera_poses_drop_the_tilt(self):
        s=setup();truth=copy.deepcopy(s);truth['platform']['tilt_deg']=[0.,9.5,0.]
        modeled=touch.modeled_corners(s,'plane_45_deg.slope')
        with self.assertRaisesRegex(ValueError,'corner is probably wrong'):touch.fit_platform(s,modeled,touch.modeled_corners(truth,'plane_45_deg.slope'),tilt=True)
        from pinchy_motion.platform_setup import updated_setup
        from pinchy_motion.drawing_surfaces import normalize_setup
        tilted=updated_setup(s,'plane_45_deg',0,[.39,0.,.05],0.,'touch',[1.,2.,0.]);self.assertEqual(tilted['platform']['tilt_deg'],[1.,2.,0.])
        self.assertEqual(updated_setup(tilted,'plane_45_deg',0)['platform']['tilt_deg'],[1.,2.,0.])            # object change keeps the pose
        self.assertNotIn('tilt_deg',updated_setup(tilted,'plane_45_deg',0,[.39,0.,.05],0.,'camera')['platform'])  # a camera pose is level
        bad=copy.deepcopy(tilted);bad['platform']['tilt_deg']=[0.,11.,0.]
        with self.assertRaises(ValueError):normalize_setup(bad)
        path=Path(tempfile.mkdtemp())/'touch.json';self.assertIsNone(touch.touched_tilt(path))
        touch.write_reference(None,None,[.39,0.,.05],0.,dict(tilt_deg=[1.,2.,0.]),path);self.assertEqual(touch.touched_tilt(path),[1.,2.,0.])

    def test_camera_correction_follows_the_platform(self):
        path=Path(tempfile.mkdtemp())/'touch.json'
        self.assertEqual(touch.corrected([.3,0,.03],10.,path)[2],False)   # no touch-off yet: unchanged
        touch.write_reference([.30,.00,.030],0.,[.305,.002,.0285],1.5,dict(patch_id='x'),path)
        xyz,yaw,applied=touch.corrected([.30,.00,.030],0.,path)
        self.assertTrue(applied);self.assertTrue(np.allclose(xyz,[.305,.002,.0285]));self.assertAlmostEqual(yaw,1.5)
        # Platform moved and turned 90°: the offset turns with it.
        xyz,yaw,_=touch.corrected([.35,.05,.030],90.,path)
        self.assertTrue(np.allclose(xyz,[.35-.002,.05+.005,.0285]));self.assertAlmostEqual(yaw,91.5)
        touch.write_reference(None,None,[.305,.002,.0285],1.5,{},path)
        self.assertFalse(touch.corrected([.3,0,.03],0.,path)[2])


if __name__=='__main__':unittest.main()
