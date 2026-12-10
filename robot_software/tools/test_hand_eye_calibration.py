#!/usr/bin/env python3
"""Offline checks for tools/hand_eye_calibration.py: synthetic arm poses, known camera, noisy corners."""
import json
import math
import sys
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hand_eye_calibration as he

ROOT = Path(__file__).resolve().parents[1]


def pose(rotvec_deg, xyz):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_rotvec(np.radians(rotvec_deg)).as_matrix()
    matrix[:3, 3] = xyz
    return matrix


def synthetic(count=20, noise_px=0.2, seed=1, wrong_mm=40., wrong_deg=6.):
    rng = np.random.default_rng(seed)
    assumed = np.array(json.loads((ROOT / 'calibration/camera_extrinsics.json').read_text())['base_from_color_optical'])
    # Roughly today's disagreement: centimetres out and a few degrees turned.
    error = pose([0, 0, wrong_deg], np.array([.6, -.5, .6]) * wrong_mm / 1000)
    truth = error @ assumed
    holder_from_tag = pose([0, 80, 0], [0.01, -0.03, 0.02])
    camera_matrix = np.array([[385., 0, 320], [0, 385., 240], [0, 0, 1]])
    poses = []
    for i in range(count):
        # Tag about 0.35 m in front of the camera, facing it, with spread in position and angle.
        camera_from_tag = pose(np.r_[180, 0, 0] + rng.uniform(-25, 25, 3), [rng.uniform(-.08, .08), rng.uniform(-.06, .06), rng.uniform(.3, .45)])
        base_from_tag = truth @ camera_from_tag
        holder = base_from_tag @ he.invert(holder_from_tag)
        # The wrist link sits before a pen-pitch joint that changes per pose, so it is not rigid with the tag.
        wrist = holder @ pose([rng.uniform(-30, 30), 0, 0], [0, 0, -0.05])
        world = (base_from_tag @ np.c_[he.tag_points(0.03), np.ones(4)].T)[:3].T
        pixels = he.project(camera_matrix, truth, world) + rng.normal(0, noise_px, (4, 2))
        poses.append(dict(corners=pixels.tolist(), links=dict(pen_holder_link=holder.tolist(), wrist_roll_link=wrist.tolist())))
    data = dict(tag_id=34, tag_size_m=0.03, camera_matrix=camera_matrix.tolist(),
                base_from_camera_at_capture=assumed.tolist(), reference_point_m=[0.38, 0., 0.04], poses=poses)
    return data, truth, holder_from_tag


class HandEye(unittest.TestCase):
    def test_recovers_camera_from_a_4cm_6deg_wrong_start(self):
        data, truth, holder_from_tag = synthetic()
        result = he.solve(data, links=['pen_holder_link', 'wrist_roll_link'])
        fitted = np.array(result['base_from_color_optical'])
        self.assertEqual(result['tag_link'], 'pen_holder_link')
        self.assertLess(np.linalg.norm(fitted[:3, 3] - truth[:3, 3]) * 1000, 2.0)
        self.assertLess(Rotation.from_matrix(fitted[:3, :3].T @ truth[:3, :3]).magnitude() * 180 / math.pi, 0.3)
        # What matters for drawing: a point at the platform lands within a millimetre.
        point = np.r_[0.38, 0., 0.04, 1.]
        self.assertLess(np.linalg.norm((fitted @ he.invert(truth) @ point)[:3] - point[:3]) * 1000, 1.0)
        self.assertLess(result['rms_px'], 0.5)
        self.assertLess(result['leave_one_out_mm']['p95'], 1.5)
        self.assertTrue(result['ok'], result['problems'])
        self.assertGreater(result['change']['camera_origin_mm'], 20)

    def test_fitted_tag_size_cross_check(self):
        data, _, _ = synthetic(seed=2)
        data['tag_size_m'] = 0.027  # user mis-measured by 10%
        result = he.solve(data, links='pen_holder_link', fit_size=True)
        self.assertAlmostEqual(result['fitted_tag_size_m'], 0.03, delta=0.0005)

    def test_flags_too_few_poses_and_bad_data(self):
        data, _, _ = synthetic(count=6, seed=3)
        result = he.solve(data, links='pen_holder_link')
        self.assertFalse(result['ok'])
        self.assertTrue(any('poses' in p for p in result['problems']))
        noisy, _, _ = synthetic(noise_px=4., seed=4)
        self.assertFalse(he.solve(noisy, links='pen_holder_link')['ok'])

    def test_targets_spread_around_seed(self):
        seed = pose([180, 0, 0], [0.35, 0., 0.15])
        targets = he.targets_around(seed, 20, 0.05, 20)
        self.assertTrue(np.allclose(targets[0], seed))
        offsets = np.array([t[:3, 3] - seed[:3, 3] for t in targets])
        self.assertLessEqual(np.abs(offsets).max(), 0.05 + 1e-12)
        self.assertGreater(offsets.std(axis=0).min(), 0.02)
        turns = [Rotation.from_matrix(seed[:3, :3].T @ t[:3, :3]).magnitude() * 180 / math.pi for t in targets]
        self.assertLessEqual(max(turns), 20 * math.sqrt(3) + 1e-9)
        self.assertGreater(max(turns), 15)


if __name__ == '__main__':
    unittest.main()
