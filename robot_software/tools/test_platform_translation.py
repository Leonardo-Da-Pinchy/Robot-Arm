"""Grid-constrained pose fits: exact rotation through noisy forward/back slides."""
import copy
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from pinchy_perception.platform import Layout,estimate
from test_platform_tracking import observations,K
from test_arm_model import fk

ROOT=Path(__file__).resolve().parents[1]


class TranslationOnlyTests(unittest.TestCase):
    def setUp(self):
        data=copy.deepcopy(Layout.load(ROOT/'src/pinchy_perception/config/platform_square_16_23.yaml').data)
        data.pop('position_constraint',None);data['orientation_constraint']['mode']='fixed'
        data['orientation_constraint']=dict(enabled=True,frame='base_link',rpy_deg=[0,0,0],yaw_offsets_deg=[0,90,180,270])
        self.layout=Layout(data)
        self.camera=fk(ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot(),{})['camera_color_optical_frame']
        self.rotations=np.array([self.camera[:3,:3].T@r for r in self.layout.fixed_base_rotations])

    def test_no_rotation_through_noisy_back_and_forth_translation(self):
        for angle,pair in [(0,[18,19]),(90,[16,17]),(180,[22,23]),(270,[20,21])]:
            expected=Rotation.from_euler('z',angle,degrees=True).as_matrix()
            previous=None
            for x in [.25,.35,.45,.55,.45,.35,.25]:
                world=np.eye(4);world[:3,:3]=expected;world[:3,3]=[x,-.04,.0333375]
                camera_pose=np.linalg.inv(self.camera)@world
                rows=observations(self.layout,camera_pose,pair,noise=.1)
                result=estimate(self.layout,rows,K,preferred_ids=pair,fixed_rotation=self.rotations)
                actual=self.camera@result['transform']
                np.testing.assert_allclose(actual[:3,:3],expected,atol=1e-12)
                if previous is not None:np.testing.assert_array_equal(actual[:3,:3],previous)
                previous=actual[:3,:3].copy()
                self.assertLess(np.linalg.norm(actual[:3,3]-world[:3,3]),.005)

    def test_missing_tf_rotation_and_nonrigid_rotation_are_rejected(self):
        for rotation in (None,np.zeros((3,3)),np.full((3,3),np.nan)):
            with self.assertRaises(ValueError):estimate(self.layout,[],K,fixed_rotation=rotation)

    def test_rotation_is_fitted_in_camera_frame_not_assumed_identity(self):
        world=np.eye(4);world[:3,3]=[.4,-.04,.0333375]
        pose=np.linalg.inv(self.camera)@world
        result=estimate(self.layout,observations(self.layout,pose,[18,19]),K,fixed_rotation=self.rotations)
        np.testing.assert_allclose((self.camera@result['transform'])[:3,:3],np.eye(3),atol=1e-12)
        np.testing.assert_allclose((self.camera@result['transform'])[:3,3],world[:3,3],atol=1e-9)

    def test_confirmed_grid_reference_replays_with_fixed_orientation(self):
        import json
        evidence=ROOT/'docs/validation/platform_translation_constraint_2026_12_08'
        data=json.loads((evidence/'capture.json').read_text());i=data['intrinsics'];matrix=np.array([[i['fx'],0,i['cx']],[0,i['fy'],i['cy']],[0,0,1.]])
        profile=json.loads((evidence/'camera_extrinsics.json').read_text())
        from build_arm_model import apply_base_rack_camera
        from camera_optics import apply as optics
        from camera_extrinsics import apply as extrinsics
        model=ET.parse(evidence/'model_before.urdf').getroot();apply_base_rack_camera(model)
        optics(model,json.loads((ROOT/'calibration/camera_optics.json').read_text()));extrinsics(model,profile)
        camera=fk(model,{})['camera_color_optical_frame'];rotations=np.array([camera[:3,:3].T@r for r in self.layout.fixed_base_rotations])
        previous=None
        for frame in data['frames']:
            result=estimate(self.layout,frame['tags'],matrix,fixed_rotation=rotations)
            pose=camera@result['transform'];corner=pose@np.r_[profile['reference_corner_local_m'],1.]
            self.assertLess(np.linalg.norm(corner[:2]-profile['reference_corner_base_xy_m']),.001)
            if previous is not None:np.testing.assert_array_equal(pose[:3,:3],previous)
            previous=pose[:3,:3].copy()

    def test_visibility_failure_frames_pass_with_direct_fixed_pose_solver(self):
        import json
        evidence=ROOT/'docs/validation/platform_visibility_2026_12_08/capture.json'
        data=json.loads(evidence.read_text());i=data['intrinsics'];matrix=np.array([[i['fx'],0,i['cx']],[0,i['fy'],i['cy']],[0,0,1.]])
        previous=None
        for frame in data['frames']:
            result=estimate(self.layout,frame['tags'],matrix,fixed_rotation=self.rotations)
            self.assertEqual(set(result['ids']),{20,21})
            self.assertLess(result['rms_px'],self.layout.max_rms)
            actual=self.camera@result['transform']
            if previous is not None:np.testing.assert_array_equal(actual[:3,:3],previous)
            previous=actual[:3,:3].copy()

    def test_direct_solver_also_supports_fixed_spacing(self):
        data=copy.deepcopy(self.layout.data);data['quality']['refine_pair_spacing']=False;layout=Layout(data)
        world=np.eye(4);world[:3,3]=[.4,-.04,.0333375];camera_pose=np.linalg.inv(self.camera)@world
        result=estimate(layout,observations(layout,camera_pose,[18,19]),K,fixed_rotation=self.rotations)
        np.testing.assert_allclose(self.camera@result['transform'],world,atol=1e-9)

    def test_direct_solver_still_rejects_bad_image_geometry(self):
        world=np.eye(4);world[:3,3]=[.4,-.04,.0333375];camera_pose=np.linalg.inv(self.camera)@world
        rows=observations(self.layout,camera_pose,[18,19]);rows[0]['corners'][0][0]+=25
        with self.assertRaises(ValueError):estimate(self.layout,rows,K,fixed_rotation=self.rotations)

    def test_out_of_bounds_initial_guess_can_refine_to_valid_bounded_fit(self):
        import json
        evidence=ROOT/'docs/validation/platform_pair_grid_lines_2026_12_08/seed_bounds.json'
        data=json.loads(evidence.read_text());i=data['intrinsics'];matrix=np.array([[i['fx'],0,i['cx']],[0,i['fy'],i['cy']],[0,0,1.]])
        layout=Layout(data['layout_data'])
        self.assertLess(data['unbounded_initial_scale'],1-layout.spacing_fraction)
        result=estimate(layout,data['frame']['tags'],matrix,fixed_rotation=data['camera_rotation'])
        final=result['fitted_pair_spacing_m']/result['nominal_pair_spacing_m']
        self.assertGreater(final,1-self.layout.spacing_fraction);self.assertLess(final,1+self.layout.spacing_fraction)
        self.assertLess(result['rms_px'],self.layout.max_rms)

    def test_live_multi_face_west_failure_now_uses_only_18_19(self):
        import json
        data=json.loads((ROOT/'docs/validation/platform_pair_grid_lines_2026_12_08/west_live_capture.json').read_text());i=data['intrinsics']
        matrix=np.array([[i['fx'],0,i['cx']],[0,i['fy'],i['cy']],[0,0,1.]])
        for frame in data['frames']:
            result=estimate(self.layout,frame['tags'],matrix,fixed_rotation=self.rotations)
            self.assertEqual(set(result['ids']),{18,19})
            self.assertTrue(set(result['unused_ids'])<={16,17})
            self.assertLess(result['rms_px'],self.layout.max_rms)

    def test_actual_gray_grid_reference_corner_is_aligned(self):
        import json
        evidence=ROOT/'docs/validation/platform_pair_grid_lines_2026_12_08'
        data=json.loads((evidence/'reference.json').read_text());i=data['intrinsics'];matrix=np.array([[i['fx'],0,i['cx']],[0,i['fy'],i['cy']],[0,0,1.]])
        profile=json.loads((evidence/'camera_extrinsics.json').read_text())
        from build_arm_model import apply_base_rack_camera
        from camera_optics import apply as optics
        from camera_extrinsics import apply as extrinsics
        model=ET.parse(evidence/'model_before.urdf').getroot();apply_base_rack_camera(model)
        optics(model,json.loads((ROOT/'calibration/camera_optics.json').read_text()));extrinsics(model,profile)
        camera=fk(model,{})['camera_color_optical_frame'];rotations=np.array([camera[:3,:3].T@r for r in self.layout.fixed_base_rotations])
        for frame in data['frames'][::3]:
            pose=camera@estimate(self.layout,frame['tags'],matrix,fixed_rotation=rotations)['transform']
            corner=pose@np.r_[profile['reference_corner_local_m'],1.]
            np.testing.assert_allclose(corner[:2],[.2,-.1],atol=.0002)


if __name__=='__main__':unittest.main()
