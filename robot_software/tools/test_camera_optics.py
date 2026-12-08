"""SDK optical-frame inversion and distortion-map regression checks (no device)."""
import copy
import json
from pathlib import Path
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import numpy as np
import pyrealsense2 as rs
from camera_optics import apply, color_pose
from pinchy_perception.camera import rectification_maps
from test_arm_model import transform

ROOT=Path(__file__).resolve().parents[1]


class CameraOpticsTests(unittest.TestCase):
    def setUp(self):
        self.profile=json.loads((ROOT/'calibration/camera_optics.json').read_text())
        self.root=ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot()

    def test_factory_child_pose_inverts_sdk_mapping_exactly_once(self):
        depth=transform(self.root.find("joint[@name='camera_depth_optical_frame_fixed']/origin"))
        pose=color_pose(self.profile,depth)
        sdk=rs.extrinsics()
        sdk.rotation=self.profile['depth_to_color_rotation_column_major']
        sdk.translation=self.profile['depth_to_color_translation_m']
        for point in ([0,0,0],[.1,-.2,.4],[-.3,.2,.8]):
            color=rs.rs2_transform_point_to_point(sdk,point)
            np.testing.assert_allclose(pose@np.r_[color,1],depth@np.r_[point,1],atol=1e-7)

    def test_only_rgb_optical_origin_changes_and_mount_stays_nominal(self):
        from build_arm_model import apply_base_rack_camera
        apply_base_rack_camera(self.root)
        before=copy.deepcopy(self.root)
        apply(self.root,self.profile)
        color=self.root.find("joint[@name='camera_color_optical_frame_fixed']/origin")
        before.find("joint[@name='camera_color_optical_frame_fixed']/origin").attrib.update(color.attrib)
        self.assertEqual(ET.tostring(before),ET.tostring(self.root))
        np.testing.assert_allclose([float(x) for x in self.root.find("joint[@name='camera_link_fixed']/origin").get('xyz').split()],[-.01978853256,-.1393496428,.0591])
        from migrate_camera_references import verify
        nominal=copy.deepcopy(self.root);apply_base_rack_camera(nominal)
        verify(ET.tostring(nominal,encoding='unicode'),ET.tostring(self.root,encoding='unicode'),allow_color_optical=True)
        with self.assertRaises(ValueError):verify(ET.tostring(nominal,encoding='unicode'),ET.tostring(self.root,encoding='unicode'))

    def test_bad_sensor_calibration_is_rejected(self):
        for key,value in [('serial_number',''),('depth_to_color_translation_m',[0,0,float('nan')]),
                          ('depth_to_color_rotation_column_major',[0]*9),('depth_to_color_translation_m',[0,0,1])]:
            with self.assertRaises(ValueError):color_pose({**self.profile,key:value},np.eye(4))

    def test_different_physical_camera_cannot_reuse_serial_bound_optics(self):
        from pinchy_perception.camera import RealSenseRGB
        device=Mock()
        device.get_info.side_effect=lambda key:'RealSense D455' if key==rs.camera_info.name else 'different-camera'
        context=Mock();context.query_devices.return_value=[device]
        with patch('pinchy_perception.camera.rs.context',return_value=context), patch('pinchy_perception.camera.rs.pipeline') as pipeline:
            with self.assertRaisesRegex(RuntimeError,'serial differs'):RealSenseRGB()
            pipeline.return_value.start.assert_not_called()

    def test_inverse_brown_rectification_preserves_sdk_rays_across_image(self):
        # Same distortion and field of view as the recorded RGB factory profile,
        # downsampled only to keep this SDK-only geometric test fast.
        intr=rs.intrinsics();intr.width=80;intr.height=60
        intr.fx=384.5248107910156/8;intr.fy=384.0485534667969/8
        intr.ppx=328.0062255859375/8;intr.ppy=241.0393829345703/8
        intr.model=rs.distortion.inverse_brown_conrady
        intr.coeffs=[-.05742739886045456,.06771715730428696,-.00013375365233514458,.0008140895515680313,-.021595953032374382]
        matrix=np.array([[intr.fx,0,intr.ppx],[0,intr.fy,intr.ppy],[0,0,1]])
        mx,my=rectification_maps(intr,matrix,np.array(intr.coeffs))
        for row in (4,15,30,45,55):
            for col in (4,20,40,60,75):
                ray=rs.rs2_deproject_pixel_to_point(intr,[float(mx[row,col]),float(my[row,col])],1.)
                ideal=[intr.fx*ray[0]+intr.ppx,intr.fy*ray[1]+intr.ppy]
                np.testing.assert_allclose(ideal,[col,row],atol=.04)


if __name__=='__main__':unittest.main()
