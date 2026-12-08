#!/usr/bin/python3
"""Report nominal CAD optical frames and optional connected D455 factory extrinsics.

Read-only: never starts a camera pipeline, publishes TF, or commands hardware.
"""
import argparse,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import xml.etree.ElementTree as ET


def inspect(factory=False):
    root=Path(__file__).resolve().parents[1]
    model=ET.parse(root/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot()
    frames={'base_link':np.eye(4)}
    joints=list(model.findall("joint[@type='fixed']"))
    while joints:
        progressed=False
        for joint in list(joints):
            parent=joint.find('parent').get('link')
            if parent not in frames:continue
            origin=joint.find('origin');local=np.eye(4)
            local[:3,:3]=Rotation.from_euler('xyz',np.fromstring(origin.get('rpy','0 0 0'),sep=' ')).as_matrix()
            local[:3,3]=np.fromstring(origin.get('xyz','0 0 0'),sep=' ')
            frames[joint.find('child').get('link')]=frames[parent]@local
            joints.remove(joint);progressed=True
        if not progressed:break
    result=dict(model='RealSense D455',apriltag_image_frame='camera_color_optical_frame',stream_started=False,
        base_to_nominal_depth_optical=frames['camera_depth_optical_frame'].tolist(),
        base_to_nominal_color_optical=frames['camera_color_optical_frame'].tolist(),
        mount_calibrated=False,source='Shared robot description; nominal December 2 CAD mount; see calibration/camera_optics.json for RGB/depth sensor calibration')
    if factory:
        import pyrealsense2 as rs
        devices=[d for d in rs.context().query_devices() if 'D455' in d.get_info(rs.camera_info.name)]
        if len(devices)!=1:raise RuntimeError('Expected exactly one connected D455')
        device=devices[0];profiles=[p for s in device.query_sensors() for p in s.get_stream_profiles()]
        depth=next(p for p in profiles if p.stream_type()==rs.stream.depth)
        color=next(p for p in profiles if p.stream_type()==rs.stream.color)
        extrinsics=depth.get_extrinsics_to(color)
        # SDK: p_color = R_depth_to_color p_depth + t_depth_to_color.
        # TF child pose is the INVERSE, not this SDK coordinate mapping.
        mapping=np.eye(4);mapping[:3,:3]=np.array(extrinsics.rotation).reshape(3,3,order='F');mapping[:3,3]=extrinsics.translation
        result.update(connected_model=device.get_info(rs.camera_info.name),
            sdk_depth_coordinates_to_color_coordinates=mapping.tolist(),
            depth_optical_to_factory_color_optical=np.linalg.inv(mapping).tolist(),
            base_to_color_using_nominal_mount_and_factory_internal= (frames['camera_depth_optical_frame']@np.linalg.inv(mapping)).tolist(),
            note='Factory internal calibration does not calibrate the printed mount. Report only; live TF unchanged.')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--factory',action='store_true');parser.add_argument('--out',type=Path);args=parser.parse_args()
    data=json.dumps(inspect(args.factory),indent=2)+'\n';print(data,end='')
    if args.out:args.out.write_text(data)
