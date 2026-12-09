#!/usr/bin/env python3
"""Face-corner touch-off: physical corners, level rigid fit, and the camera correction."""
import copy,json,math,sys,tempfile,unittest
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/pinchy_motion'))
from pinchy_motion import face_touch_off as touch
from pinchy_motion.drawing_surfaces import read_setup,surface_point


def setup():return read_setup(ROOT/'calibration/drawing_setup.json')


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
