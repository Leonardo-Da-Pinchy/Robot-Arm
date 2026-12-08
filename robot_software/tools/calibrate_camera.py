#!/usr/bin/env python3
"""Capture existing TF2-derived platform observations and fit an estimated correction.

No camera ownership, TF broadcasts, servo commands or ROS stack restarts.
"""
import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import statistics
import time

from camera_extrinsics import from_reported_bias

ROOT = Path(__file__).resolve().parents[1]


def stable_center(samples):
    if len(samples) < 15:
        raise ValueError('Need at least 15 fresh physical observations')
    points = [sample['xyz_m'] for sample in samples]
    center = [statistics.mean(p[i] for p in points) for i in range(3)]
    if max(math.dist(p, center) for p in points) > .002:
        raise ValueError('Platform position unstable by more than 2 mm; keep it still and retry')
    # Quaternion distance is invariant to the equivalent q/-q representation.
    first = samples[0]['quaternion_xyzw']
    for sample in samples:
        dot = abs(sum(a*b for a, b in zip(first, sample['quaternion_xyzw'])))
        if 2*math.acos(min(1., dot)) > math.radians(.5):
            raise ValueError('Platform orientation unstable by more than 0.5 degrees')
    return center


def capture(timeout):
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from std_msgs.msg import String
    from geometry_msgs.msg import PoseStamped
    from tf2_ros import Buffer, TransformListener
    from rclpy.time import Time
    import numpy as np
    import xml.etree.ElementTree as ET
    from scipy.spatial.transform import Rotation

    # Verify that the running transform matches the uncorrected reference model.
    # Do not silently fit a nominal overlay to already corrected observations.
    nominal = ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot()
    from build_arm_model import apply_base_rack_camera
    apply_base_rack_camera(nominal)
    from camera_optics import apply as apply_camera_optics
    apply_camera_optics(nominal, json.loads((ROOT/'calibration/camera_optics.json').read_text()))
    expected = np.eye(4)
    for name in ('camera_link_fixed', 'camera_color_optical_frame_fixed'):
        origin = nominal.find(f"joint[@name='{name}']/origin")
        local = np.eye(4)
        local[:3, :3] = Rotation.from_euler('xyz', [float(x) for x in origin.get('rpy').split()]).as_matrix()
        local[:3, 3] = [float(x) for x in origin.get('xyz').split()]
        expected = expected @ local
    rclpy.init()
    node = rclpy.create_node('pinchy_camera_calibration_capture')
    buffer = Buffer(); listener = TransformListener(buffer, node)
    statuses = {}; poses = {}; samples = []; accepted = set(); reason = 'No tracker observations'

    def status_callback(message):
        nonlocal reason
        try:
            data = json.loads(message.data)
            if (data.get('tracking_valid') is not True or data.get('source') != 'realsense'
                    or data.get('mock_only') is not False or data.get('base_transform_available') is not True
                    or data.get('frame') != 'camera_color_optical_frame'
                    or data.get('child_frame') != 'observed_platform'):
                reason = data.get('reason', 'Tracker not ready'); return
            statuses[data['stamp_ns']] = data
            while len(statuses) > 100: statuses.pop(next(iter(statuses)))
        except (ValueError, KeyError, TypeError):
            reason = 'Invalid tracker status'

    def pose_callback(message):
        if message.header.frame_id != 'base_link': return
        stamp = message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec
        p, q = message.pose.position, message.pose.orientation
        poses[stamp] = dict(xyz_m=[p.x, p.y, p.z], quaternion_xyzw=[q.x, q.y, q.z, q.w])
        while len(poses) > 100: poses.pop(next(iter(poses)))

    node.create_subscription(String, '/pinchy_perception/status', status_callback,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(PoseStamped, '/pinchy_perception/platform_pose_base', pose_callback, 10)
    try:
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            for stamp in sorted((poses.keys() & statuses.keys()) - accepted):
                age = (node.get_clock().now().nanoseconds-stamp)*1e-9
                if not 0 <= age <= .25: continue
                try:
                    relation = buffer.lookup_transform('base_link', 'camera_color_optical_frame',
                                                       Time(nanoseconds=stamp)).transform
                except Exception:
                    reason = 'No matching camera TF'; continue
                q, p = relation.rotation, relation.translation
                running = np.eye(4)
                running[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
                running[:3, 3] = [p.x, p.y, p.z]
                if not np.allclose(running, expected, atol=1e-8, rtol=0):
                    raise ValueError('Running camera TF is not nominal; refusing to apply the bias twice')
                sample = dict(poses[stamp], stamp_ns=stamp)
                if any(not math.isfinite(x) for x in sample['xyz_m']+sample['quaternion_xyzw']):
                    raise ValueError('Nonfinite observed pose')
                accepted.add(stamp); samples.append(sample)
                # Require one recent, contiguous batch rather than accumulating old sightings.
                samples = [s for s in samples if stamp-s['stamp_ns'] <= 2_000_000_000]
                if len(samples) >= 15:
                    return stable_center(samples), samples
        raise ValueError('Capture timed out: '+reason+'. Keep the platform visible and stationary in the reference area.')
    finally:
        node.destroy_node(); rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inward-mm', type=float, default=9.525)
    parser.add_argument('--yaw-deg', type=float, default=2.44)
    parser.add_argument('--timeout', type=float, default=10.)
    parser.add_argument('--save', action='store_true', help='Back up and replace calibration/camera_extrinsics.json')
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or not 1 <= args.timeout <= 30:
        parser.error('timeout must be 1..30 seconds')
    target = ROOT/'calibration/camera_extrinsics.json'
    existing = target.read_bytes()
    if json.loads(existing).get('enabled'):
        parser.error('A correction is already enabled; review it before capturing another')
    try:
        center, samples = capture(args.timeout)
        profile = from_reported_bias(center, args.inward_mm, args.yaw_deg)
        profile['captured_at'] = datetime.now(timezone.utc).isoformat()
        profile['observations'] = samples
        output = json.dumps(profile, indent=2, allow_nan=False)+'\n'
        if args.save:
            # Check for concurrent calibration edits before writing.
            if target.read_bytes() != existing:
                raise ValueError('Calibration changed during capture; refusing to overwrite')
            backup = target.with_name(target.name+'.'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')+'.bak')
            with backup.open('xb') as stream: stream.write(existing)
            temporary = target.with_name(target.name+f'.{os.getpid()}.tmp')
            with temporary.open('x') as stream: stream.write(output)
            temporary.replace(target)
        print(output, end='')
    except (ValueError, RuntimeError) as error:
        parser.exit(1, str(error)+'\n')


if __name__ == '__main__':
    main()
