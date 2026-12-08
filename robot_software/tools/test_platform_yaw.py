"""Continuous flat-platform yaw with calibrated camera and constant height."""
import copy,json,time,unittest
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from pinchy_perception.platform import Layout,estimate
from test_platform_tracking import observations,K

ROOT=Path(__file__).resolve().parents[1]
class PlanarYawTests(unittest.TestCase):
    def setUp(self):
        self.layout=Layout.load(ROOT/'calibration/platform_tags.yaml')
        self.camera=np.array(json.loads((ROOT/'calibration/camera_extrinsics.json').read_text())['base_from_color_optical'])
        r=self.camera[:3,:3]
        self.rotations=np.array([r.T@b for b in self.layout.fixed_base_rotations])
        self.plane=dict(origin=r.T@(np.array([0,0,self.layout.fixed_height_m])-self.camera[:3,3]),basis=r.T[:,:2])
    def run_pose(self,angle,pair,xy=(.35,-.04),noise=0):
        expected=np.eye(4);expected[:3,:3]=Rotation.from_euler('z',angle,degrees=True).as_matrix();expected[:3,3]=[*xy,self.layout.fixed_height_m]
        rows=observations(self.layout,np.linalg.inv(self.camera)@expected,pair,noise=noise)
        result=estimate(self.layout,rows,K,fixed_rotation=self.rotations,translation_plane=self.plane)
        return expected,self.camera@result['transform'],result
    def test_arbitrary_rotations_for_every_face_and_wraparound(self):
        for offset,pair in ((0,[18,19]),(90,[16,17]),(180,[22,23]),(270,[20,21])):
            for delta in (-38,-17,0,23,41):
                with self.subTest(angle=offset+delta,pair=pair):
                    expected,actual,_=self.run_pose(offset+delta,pair)
                    np.testing.assert_allclose(actual,expected,atol=1e-7)
    def test_noisy_rotated_slides_keep_height_and_stable_yaw(self):
        for x in (.25,.35,.45,.35,.25):
            expected,actual,_=self.run_pose(113,[16,17],(x,-.04),noise=.05)
            self.assertAlmostEqual(actual[2,3],self.layout.fixed_height_m,places=12)
            self.assertLess(Rotation.from_matrix(actual[:3,:3].T@expected[:3,:3]).magnitude(),np.deg2rad(.4))
            self.assertLess(np.linalg.norm(actual[:2,3]-expected[:2,3]),.001)
    def test_spacing_error_does_not_turn_into_rotation(self):
        layout=copy.deepcopy(self.layout)
        from test_platform_tracking import observations
        expected=np.eye(4);expected[:3,:3]=Rotation.from_euler('z',107,degrees=True).as_matrix();expected[:3,3]=[.35,-.04,self.layout.fixed_height_m]
        pair=[16,17];centers=np.array([layout.tags[i]['transform'][:3,3] for i in pair]);middle=centers.mean(0)
        for i in pair:layout.tags[i]['corners']+=(layout.tags[i]['transform'][:3,3]-middle)*.04
        rows=observations(layout,np.linalg.inv(self.camera)@expected,pair)
        result=estimate(self.layout,rows,K,fixed_rotation=self.rotations,translation_plane=self.plane)
        np.testing.assert_allclose(self.camera@result['transform'],expected,atol=1e-7)
    def test_prior_position_is_preserved_on_all_saved_grid_checks(self):
        data=copy.deepcopy(self.layout.data)
        data['orientation_constraint'].update(mode='fixed',yaw_offsets_deg=[0,90,180,270])
        original=Layout(data);rotations=np.array([self.camera[:3,:3].T@r for r in original.fixed_base_rotations])
        folder=ROOT/'docs/validation/platform_multireference_2026_12_08'
        for name in ('holdout','middle_left','middle_right'):
            reference=json.loads((folder/(name+'.json')).read_text());i=reference['capture']['intrinsics']
            matrix=np.array([[i['fx'],0,i['cx']],[0,i['fy'],i['cy']],[0,0,1.]])
            for frame in reference['capture']['frames'][::5]:
                before=estimate(original,frame['tags'],matrix,fixed_rotation=rotations,translation_plane=self.plane)
                after=estimate(self.layout,frame['tags'],matrix,fixed_rotation=self.rotations,translation_plane=self.plane)
                self.assertTrue(after['position_preserved'],name)
                np.testing.assert_allclose(after['transform'][:3,3],before['transform'][:3,3],atol=1e-12,rtol=0)
                self.assertLessEqual(after['rms_px'],self.layout.max_rms)
                self.assertLessEqual(after['max_error_px'],self.layout.max_error)

    def test_small_rotation_is_measured_even_when_position_is_preserved(self):
        for angle,preserve in ((90.1,True),(90.5,False)):
            expected,actual,result=self.run_pose(angle,[16,17])
            self.assertEqual(result['position_preserved'],preserve)
            np.testing.assert_allclose(actual[:3,:3],expected[:3,:3],atol=1e-8)
            self.assertLess(np.linalg.norm(actual[:3,3]-expected[:3,3]),.002)

    def test_missing_plane_and_bad_detections_still_fail(self):
        with self.assertRaises(ValueError):estimate(self.layout,[],K,fixed_rotation=self.rotations)
        with self.assertRaises(ValueError):estimate(self.layout,[],K,fixed_rotation=self.rotations,translation_plane=self.plane)
        data=copy.deepcopy(self.layout.data);data['position_constraint']['enabled']=False
        with self.assertRaisesRegex(ValueError,'tracking plane'):Layout(data)

if __name__=='__main__':unittest.main()
