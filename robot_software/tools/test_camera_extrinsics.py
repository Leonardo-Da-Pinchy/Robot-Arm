"""Check correction direction, reference anchoring and protected robot geometry."""
import copy
import json
import math
from pathlib import Path
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from camera_extrinsics import apply, correction, from_reported_bias, refine_camera_translation, optical_center
from calibrate_camera import stable_center
from test_arm_model import fk

ROOT = Path(__file__).resolve().parents[1]


class CameraExtrinsicsTests(unittest.TestCase):
    def setUp(self):
        self.root = ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot()
        # Synthetic references, deliberately off the base X axis.
        self.profile = dict(schema_version=1, frame='base_link', enabled=True,
                            yaw_correction_deg=2.44,
                            actual_center_m=[.25, .10, .04],
                            reported_center_m=[.26, .11, .04])

    def test_reference_center_and_orientation_corrected_together(self):
        before = fk(self.root, {})['camera_color_optical_frame']
        camera_point = np.linalg.inv(before) @ np.r_[self.profile['reported_center_m'], 1]
        apply(self.root, self.profile)
        after = fk(self.root, {})['camera_color_optical_frame']
        np.testing.assert_allclose((after @ camera_point)[:3], self.profile['actual_center_m'], atol=1e-12)
        expected = Rotation.from_euler('z', 2.44, degrees=True).as_matrix()
        np.testing.assert_allclose(after[:3, :3] @ before[:3, :3].T, expected, atol=1e-12)
        # Repeat at other points to check rigid composition, not a radial scaling.
        angle, shift = correction(self.profile)
        delta = np.eye(4); delta[:3, :3] = expected; delta[:3, 3] = shift
        for point in ([0, 0, .4, 1], [.1, -.2, .6, 1]):
            np.testing.assert_allclose(after @ point, delta @ before @ point, atol=1e-12)
        self.assertAlmostEqual(angle, math.radians(2.44))

    def test_only_camera_mount_origin_changes(self):
        before = copy.deepcopy(self.root)
        apply(self.root, self.profile)
        before.find("joint[@name='camera_link_fixed']/origin").attrib.update(
            self.root.find("joint[@name='camera_link_fixed']/origin").attrib)
        self.assertEqual(ET.tostring(before), ET.tostring(self.root))
        wrist = self.root.find("joint[@name='wrist_roll']")
        self.assertEqual(wrist.get('type'), 'revolute')
        self.assertAlmostEqual(float(wrist.find('limit').get('upper')), math.radians(200))
        self.assertAlmostEqual(float(wrist.find('limit').get('lower')), math.radians(-200))

    def test_pending_profile_leaves_model_unchanged(self):
        profile = dict(schema_version=1, frame='base_link', enabled=False,
                       actual_center_m=None, reported_center_m=None)
        before = ET.tostring(self.root)
        apply(self.root, profile)
        self.assertEqual(ET.tostring(self.root), before)

    def test_full_rebuild_preserves_current_model(self):
        import build_arm_model
        destination = ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf'
        with patch.object(Path, 'write_text', autospec=True) as write:
            build_arm_model.build()
        write.assert_called_once()
        self.assertEqual(write.call_args.args[0], destination)
        self.assertEqual(write.call_args.args[1], destination.read_text())

    def test_invalid_or_missing_references_fail_before_mutation(self):
        for key, value in [('actual_center_m', None), ('reported_center_m', [0, 0]),
                           ('yaw_correction_deg', float('nan')), ('enabled', 'true'),
                           ('actual_center_m', [0, float('inf'), 0]), ('frame', 'camera_link')]:
            profile = {**self.profile, key: value}
            before = ET.tostring(self.root)
            with self.assertRaises(ValueError):
                apply(self.root, profile)
            self.assertEqual(ET.tostring(self.root), before)

    def test_bias_capture_moves_reference_inward_without_changing_height(self):
        for reported in ([.3, .2, .04], [-.2, .3, .05], [.4, 0, .1]):
            profile = from_reported_bias(reported, 9.525, 2.44)
            actual = profile['actual_center_m']
            self.assertAlmostEqual(math.dist(reported, actual), .009525)
            self.assertAlmostEqual(math.hypot(*reported[:2])-math.hypot(*actual[:2]), .009525)
            self.assertEqual(actual[2], reported[2])
            angle, translation = correction(profile)
            rotated = Rotation.from_euler('z', angle).apply(reported)
            np.testing.assert_allclose(rotated+translation, actual, atol=1e-12)

    def test_bias_capture_rejects_ambiguous_or_invalid_reference(self):
        for point, inward in [([0, 0, .1], 9.525), ([.001, 0, .1], 9.525),
                               ([.3, 0, 0], -1), ([.3, 0, 0], float('nan'))]:
            with self.assertRaises(ValueError): from_reported_bias(point, inward, 2.44)

    def test_stationary_observations_required(self):
        sample = dict(xyz_m=[.3, .1, .04], quaternion_xyzw=[0, 0, 0, 1])
        samples = [copy.deepcopy(sample) for _ in range(15)]
        np.testing.assert_allclose(stable_center(samples), sample['xyz_m'])
        with self.assertRaises(ValueError): stable_center(samples[:5])
        samples[-1]['xyz_m'][0] += .01
        with self.assertRaises(ValueError): stable_center(samples)
        samples[-1] = copy.deepcopy(sample)
        samples[-1]['quaternion_xyzw'] = Rotation.from_euler('z', 1, degrees=True).as_quat().tolist()
        with self.assertRaises(ValueError): stable_center(samples)

    def test_reference_migration_rejects_changes_outside_camera_mount(self):
        from migrate_camera_references import verify
        before = ET.tostring(self.root, encoding='unicode')
        apply(self.root, self.profile)
        verify(before, ET.tostring(self.root, encoding='unicode'))
        self.root.find("joint[@name='shoulder_pan']/origin").set('xyz', '0 0 0')
        with self.assertRaises(ValueError):
            verify(before, ET.tostring(self.root, encoding='unicode'))

    def test_optical_translation_refinement_preserves_yaw_and_shifts_every_point(self):
        from build_arm_model import apply_base_rack_camera
        apply_base_rack_camera(self.root)
        apply(self.root, self.profile)
        before = fk(self.root, {})['camera_color_optical_frame']
        yaw = float(self.root.find("joint[@name='camera_link_fixed']/origin").get('rpy').split()[2])
        offset = [-.00635, 0., -.003175]
        refined = refine_camera_translation(self.profile, offset, yaw)
        self.assertEqual(refined['yaw_correction_deg'], self.profile['yaw_correction_deg'])
        apply_base_rack_camera(self.root)
        apply(self.root, refined)
        after = fk(self.root, {})['camera_color_optical_frame']
        delta = before[:3, :3] @ offset
        np.testing.assert_allclose(after[:3, 3]-before[:3, 3], delta, atol=1e-11)
        np.testing.assert_allclose(after[:3, :3], before[:3, :3], atol=1e-12)
        np.testing.assert_allclose(before[:3, :3].T @ delta, offset, atol=1e-11)

    def test_yaw_only_keeps_rgb_center_fixed_and_rotates_rays(self):
        before=fk(self.root,{})['camera_color_optical_frame']
        np.testing.assert_allclose(optical_center(self.root),before[:3,3],atol=1e-12)
        profile=dict(schema_version=1,frame='base_link',enabled=True,mode='yaw_only',
                     pivot_frame='camera_color_optical_frame',yaw_correction_deg=2.44)
        apply(self.root,profile)
        after=fk(self.root,{})['camera_color_optical_frame']
        np.testing.assert_allclose(after[:3,3],before[:3,3],atol=1e-12)
        rotation=Rotation.from_euler('z',2.44,degrees=True).as_matrix()
        np.testing.assert_allclose(after[:3,:3],rotation@before[:3,:3],atol=1e-12)
        center=before[:3,3]
        for point in ([0,0,.225,1],[.1,-.2,.4,1],[0,0,1.,1]):
            np.testing.assert_allclose((after@point)[:3],center+rotation@((before@point)[:3]-center),atol=1e-12)

    def test_yaw_only_rejects_position_adjustments_or_wrong_pivot(self):
        profile=dict(schema_version=1,frame='base_link',enabled=True,mode='yaw_only',
                     pivot_frame='camera_color_optical_frame',yaw_correction_deg=2.44)
        for change in ({'actual_center_m':[0,0,0]},{'reported_center_m':[0,0,0]},
                       {'translation_refinements':[{}]},{'pivot_frame':'base_link'}):
            with self.assertRaises(ValueError):apply(self.root,{**profile,**change})


if __name__ == '__main__':
    unittest.main()
