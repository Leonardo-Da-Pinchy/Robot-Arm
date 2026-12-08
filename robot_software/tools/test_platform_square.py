"""New square platform: black-edge insets, four face pairs and Velcro datum."""
import copy
from pathlib import Path
import unittest

import numpy as np
from scipy.spatial.transform import Rotation
from pinchy_perception.platform import Layout,estimate
from test_platform_tracking import observations,K
import test_platform_tracking as tracking

ROOT=Path(__file__).resolve().parents[1]


class SquarePlatformTests(unittest.TestCase):
    def setUp(self):
        data=copy.deepcopy(Layout.load(ROOT/'src/pinchy_perception/config/platform_square_16_23.yaml').data)
        # These geometry/replay tests exercise the measured-pose path; fixed
        # grid orientation has its own translation sweeps and ROS test below.
        data.pop('orientation_constraint',None);data.pop('position_constraint',None);self.layout=Layout(data)

    def test_body_and_support_are_separate_and_top_origin_is_preserved(self):
        recipe=self.layout.data['rectangular_8']
        np.testing.assert_allclose(recipe['size_m'],[.1190625,.1190625,.03175],atol=1e-12)
        self.assertAlmostEqual(recipe['size_m'][2]+self.layout.bottom_standoff,.0333375)
        data=copy.deepcopy(self.layout.data);data.pop('face_registration',None)
        self.assertTrue(all(abs(tag['transform'][2,3]+.015875)<1e-12 for tag in Layout(data).tags.values()))

    def test_all_new_pairs_and_no_legacy_ids(self):
        self.assertEqual(set(self.layout.tags),set(range(16,24)))
        self.assertEqual({frozenset(p) for p in self.layout.face_pairs},
                         {frozenset(p) for p in [(16,17),(18,19),(20,21),(22,23)]})
        self.assertFalse(self.layout.verified)

    def test_each_asymmetric_center_uses_its_own_edge_inset(self):
        data=copy.deepcopy(self.layout.data);data['rectangular_8'].pop('face_pair_spacing_m',None);data.pop('face_registration',None)
        raw_layout=Layout(data)
        # Independent centers in mm: front/north 16 is viewer-left (+X),
        # west 18 viewer-left (+Y), south 20 viewer-left (-X), east 22 left (-Y).
        expected={16:[46.0375,59.53125,-15.875],17:[-46.0375,59.53125,-15.875],
                  18:[-59.53125,44.45,-15.875],19:[-59.53125,-44.45,-15.875],
                  20:[-46.0375,-59.53125,-15.875],21:[46.0375,-59.53125,-15.875],
                  22:[59.53125,-44.45,-15.875],23:[59.53125,46.0375,-15.875]}
        for tag_id,center in expected.items():
            np.testing.assert_allclose(raw_layout.tags[tag_id]['transform'][:3,3]*1000,center,atol=1e-10)
        east_mid=(raw_layout.tags[22]['transform'][:3,3]+raw_layout.tags[23]['transform'][:3,3])/2
        self.assertAlmostEqual(east_mid[1],.00079375)

    def test_calibrated_east_spacing_keeps_asymmetric_midpoint_and_face_plane(self):
        data=copy.deepcopy(self.layout.data);data.pop('face_registration',None);data['rectangular_8']['face_pair_spacing_m']['east']=.08113
        nominal=Layout(data)
        a,b=[nominal.tags[i]['transform'][:3,3] for i in (22,23)]
        self.assertAlmostEqual(np.linalg.norm(a-b),.08113)
        np.testing.assert_allclose((a+b)/2,[.05953125,.00079375,-.015875],atol=1e-12)

    def test_all_faces_recover_pose_through_translation_and_actual_rotation(self):
        for pair in self.layout.face_pairs:
            for depth,yaw in ((.3,0.),(.5,0.),(.4,12.)):
                pose=np.eye(4)
                pose[:3,:3]=Rotation.from_euler('z',yaw,degrees=True).as_matrix()@Rotation.from_euler('y',15,degrees=True).as_matrix()@self.layout.tags[pair[0]]['transform'][:3,:3].T
                pose[:3,3]=[.02,.01,depth]
                result=estimate(self.layout,observations(self.layout,pose,pair),K)
                self.assertEqual(result['ids'],list(pair))
                np.testing.assert_allclose(result['transform'],pose,atol=1e-7)

    def test_bad_slot_insets_or_standoff_are_rejected(self):
        for changes in ({'slot_edge_insets_m':{'missing':.001}},
                        {'slot_edge_insets_m':{'WNW':-.001}},
                        {'slot_edge_insets_m':{'WNW':.1,'WSW':.1}},
                        {'face_pair_spacing_m':{'east':.2}},
                        {'face_pair_spacing_m':{'east':float('nan')}},
                        {'bottom_standoff_m':float('nan')}):
            data=copy.deepcopy(self.layout.data);data['rectangular_8'].update(changes)
            with self.assertRaises(ValueError):Layout(data)

    def test_rviz_rounded_mesh_matches_owner_body_dimensions(self):
        from pinchy_perception.node import markers
        from builtin_interfaces.msg import Time
        from visualization_msgs.msg import Marker
        body=markers(np.eye(4),Time(), 'camera_color_optical_frame',self.layout,False).markers[3]
        self.assertEqual(body.type,Marker.MESH_RESOURCE)
        self.assertIn('/2026_12_08_objects/Platform_v3.stl',body.mesh_resource)
        np.testing.assert_allclose(np.array([body.scale.x,body.scale.y,body.scale.z])*[120,120,35],[.1190625,.1190625,.03175])
        self.assertAlmostEqual(body.pose.position.z,-.03175)

    def test_recorded_22_23_failure_now_passes_without_relaxing_checks(self):
        import json
        evidence=ROOT/'docs/validation/platform_grid_calibration_2026_12_08/face_22_23.json'
        data=json.loads(evidence.read_text());i=data['intrinsics']
        matrix=np.array([[i['fx'],0,i['cx']],[0,i['fy'],i['cy']],[0,0,1.]])
        raw=copy.deepcopy(self.layout.data);raw['rectangular_8'].pop('face_pair_spacing_m')
        nominal=Layout(raw)
        for frame in data['frames']:
            with self.assertRaises(ValueError):estimate(nominal,frame['tags'],matrix)
            result=estimate(self.layout,frame['tags'],matrix)
            self.assertEqual(set(result['ids']),{22,23})
            self.assertLess(result['rms_px'],.25)

    def test_recorded_reference_corner_lands_on_owner_grid_target(self):
        import json,math
        import xml.etree.ElementTree as ET
        from test_arm_model import fk
        from build_arm_model import apply_base_rack_camera
        from camera_optics import apply as optics
        from camera_extrinsics import apply as extrinsics
        evidence=ROOT/'docs/validation/platform_grid_calibration_2026_12_08'
        data=json.loads((evidence/'reference_18_19.json').read_text());i=data['intrinsics']
        matrix=np.array([[i['fx'],0,i['cx']],[0,i['fy'],i['cy']],[0,0,1.]])
        profile=json.loads((evidence/'fitted_camera_extrinsics.json').read_text())
        model=ET.parse(evidence/'model_before.urdf').getroot();apply_base_rack_camera(model)
        optics(model,json.loads((ROOT/'calibration/camera_optics.json').read_text()));extrinsics(model,profile)
        camera=fk(model,{})['camera_color_optical_frame']
        yaws=[]
        for frame in data['frames']:
            pose=camera@estimate(self.layout,frame['tags'],matrix)['transform']
            corner=pose@np.r_[profile['reference_corner_local_m'],1]
            self.assertLess(np.linalg.norm(corner[:2]-profile['reference_corner_base_xy_m']),.001)
            yaws.append(math.degrees(math.atan2(pose[1,0],pose[0,0])))
        # This calibration fits the aggregate orientation; individual camera
        # frames retain their measured jitter rather than being yaw-locked.
        self.assertLess(abs(float(np.mean(yaws))),.01)


class SquarePlatformROSTests(tracking.PlatformROS):
    layout_file=ROOT/'src/pinchy_perception/config/platform_square_16_23.yaml'
    expected_ids=[16,17]
    camera_quaternion=Rotation.from_euler('xyz',[-np.pi/2,0,np.deg2rad(40)-np.pi/2]).as_quat().tolist()
    expect_constrained=True
    expect_position_constrained=True


if __name__=='__main__':unittest.main()
