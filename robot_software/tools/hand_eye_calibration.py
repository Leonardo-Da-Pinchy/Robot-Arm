#!/usr/bin/env python3
"""Calibrate the camera against the arm with one AprilTag fixed to the hand (eye-to-hand).

Why: the camera pose in calibration/camera_extrinsics.json was fitted to a paper grid whose
position relative to the arm was assumed, never measured, so camera and arm disagreed by
centimetres. Here the arm's own joint readings say where the hand is; the camera sees the tag
on the hand; one least-squares fit finds the camera pose (and where the tag sits on the hand)
that makes the two agree. No grid, ruler or pen length is involved.

  check            which tags the camera sees now, and how big they look
  collect          move the arm through poses around where it is now and record the hand tag
                   (moves only through the motion server: plan, then execute; Ctrl+C stops)
  solve            fit the camera pose from a recording; prints the errors, writes nothing else
  apply            install a fitted camera pose: camera_extrinsics.json, model rebuild,
                   reference migration, touch-off offset off. Restart the stack afterwards.
  platform-height  measure the platform's top height with a fitted camera pose (and set the
                   tracker's height to it with --apply)
  zeros            from one or more recordings (wide joint motion: collect --joint-scale 2.5),
                   fit joint zero offsets together with the camera and tag pose; writes nothing
                   unless --out. Shoulder pan and pen pitch zeros cannot be seen this way (a pan
                   error looks like the camera turned; a pen pitch error like the tag mounted
                   differently): verify those by touching.

Typical session (arm powered, motion server up, tag visible, a hand near Stop):
  python3 tools/hand_eye_calibration.py check --tag-id 34
  python3 tools/hand_eye_calibration.py collect --tag-id 34 --tag-size-mm 30 --out /tmp/he.json
  python3 tools/hand_eye_calibration.py solve /tmp/he.json --out /tmp/he_result.json
  python3 tools/hand_eye_calibration.py apply /tmp/he_result.json
"""
import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
CALIBRATION = ROOT / 'calibration'
# Same corner order as pinchy_perception.platform.CORNERS (the order pyapriltags reports).
CORNERS = np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])
CANDIDATE_LINKS = ('pen_holder_link', 'wrist_roll_link', 'wrist_pitch_link', 'forearm_link')
DETECTIONS = '/pinchy_perception/detections'
CAMERA_INFO = '/pinchy_perception/camera_info'
CAMERA_FRAME = 'camera_color_optical_frame'
BASE_FRAME = 'base_link'
# Quality gates for "good enough to install".
MAX_RMS_PX = 1.5
MAX_LOO_P95_MM = 3.0
MIN_POSES = 8
MIN_ROTATION_SPREAD_DEG = 15.


# ---------------------------------------------------------------- geometry

def rigid(vector):
    """6-vector (rotation vector, translation) -> 4x4."""
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_rotvec(vector[:3]).as_matrix()
    matrix[:3, 3] = vector[3:6]
    return matrix


def vector_of(matrix):
    return np.r_[Rotation.from_matrix(matrix[:3, :3]).as_rotvec(), matrix[:3, 3]]


def invert(matrix):
    result = np.eye(4)
    result[:3, :3] = matrix[:3, :3].T
    result[:3, 3] = -matrix[:3, :3].T @ matrix[:3, 3]
    return result


def project(camera_matrix, base_from_camera, points_base):
    camera = (invert(base_from_camera) @ np.c_[points_base, np.ones(len(points_base))].T)[:3]
    if np.any(camera[2] <= 1e-6):
        return None
    pixels = camera_matrix @ (camera / camera[2])
    return pixels[:2].T


def tag_points(size_m):
    return CORNERS * size_m / 2


def halton(index, base):
    result, fraction = 0., 1.
    while index > 0:
        fraction /= base
        result += fraction * (index % base)
        index //= base
    return result


def targets_around(seed, count, radius_m, tilt_deg, bounds_m=None):
    """Deterministic, well-spread poses around the seed (4x4): seed first, then Halton offsets.

    Positions move within bounds_m ([[x_lo, x_hi], [y_lo, y_hi], [z_lo, z_hi]] in base axes,
    default +-radius_m) so the spread can lean away from an object; the tool turns up to
    tilt_deg about an axis in its own frame. Spread in both makes the camera pose observable.
    """
    bounds = np.array(bounds_m if bounds_m is not None else [[-radius_m, radius_m]] * 3, float)
    poses = [seed.copy()]
    for i in range(1, count):
        unit = np.array([halton(i, b) for b in (2, 3, 5, 7, 11, 13)])
        pose = seed.copy()
        pose[:3, 3] += bounds[:, 0] + unit[:3] * (bounds[:, 1] - bounds[:, 0])
        unit = unit * 2 - 1
        pose[:3, :3] = seed[:3, :3] @ Rotation.from_rotvec(unit[3:] * math.radians(tilt_deg)).as_matrix()
        poses.append(pose)
    return poses


# Per-joint nudge (degrees) for joint-space sampling: base joints move the hand around, the
# wrist joints turn the tag so the camera sees it from different angles.
JOINT_STEP_DEG = dict(shoulder_pan=8., shoulder_lift=6., elbow_flex=8., wrist_flex=12., wrist_roll=25., pen_pitch=12.)


def joint_space_targets(model, q0, count, bounds_m, step_scale=1., margin_deg=3., attempts=4000, steps_deg=None):
    """Poses the arm can reach exactly: nudge each joint from q0, take the planner's own FK.

    Every candidate keeps the tool tip inside bounds_m (offsets from the current tip, base axes),
    so the spread can be kept away from objects. Returns [(pose 4x4, joints)], current pose first.
    """
    sys.path.insert(0, str(ROOT / 'src/pinchy_motion'))
    sys.path.insert(0, str(ROOT / 'src/pinchy_bringup'))
    import xml.etree.ElementTree as ET
    from pinchy_bringup.control_contract import JOINTS, model_limits
    from pinchy_motion.ik import BoundedIK
    root = ET.fromstring(model)
    solver = BoundedIK(root, model_limits(root))
    q0 = np.array([q0[name] for name in JOINTS], float)
    margin = math.radians(margin_deg)
    lower, upper = solver.lower + margin, solver.upper - margin
    steps = np.radians(steps_deg if steps_deg else [JOINT_STEP_DEG[name] for name in JOINTS]) * step_scale
    seed = solver.evaluate(q0)[0]
    bounds = np.array(bounds_m, float)
    out = [(seed, q0)]
    for i in range(1, attempts):
        if len(out) >= count:
            break
        unit = np.array([halton(i, b) for b in (2, 3, 5, 7, 11, 13)]) * 2 - 1
        q = np.clip(q0 + unit * steps, lower, upper)
        pose = solver.evaluate(q)[0]
        offset = pose[:3, 3] - seed[:3, 3]
        if np.all(offset >= bounds[:, 0]) and np.all(offset <= bounds[:, 1]):
            out.append((pose, q))
    return out


# ---------------------------------------------------------------- fitting

def usable_poses(data, link):
    return [p for p in data['poses'] if p.get('corners') is not None and link in p.get('links', {})]


def residuals(params, camera_matrix, link_poses, corners, size_m, fit_size):
    base_from_camera, link_from_tag = rigid(params[:6]), rigid(params[6:12])
    size = size_m * (params[12] if fit_size else 1.)
    points = tag_points(size)
    out = []
    for base_from_link, observed in zip(link_poses, corners):
        world = (base_from_link @ link_from_tag @ np.c_[points, np.ones(4)].T)[:3].T
        pixels = project(camera_matrix, base_from_camera, world)
        out.append((pixels - observed).ravel() if pixels is not None else np.full(8, 1e3))
    return np.concatenate(out)


def initial_tag_guesses(camera_matrix, base_from_camera, link_poses, corners, size_m):
    """Both planar-PnP solutions from the three largest views give link_from_tag starting points."""
    import cv2
    areas = [abs(cv2.contourArea(np.asarray(c, np.float32))) for c in corners]
    guesses = []
    for i in np.argsort(areas)[::-1][:3]:
        count, rvecs, tvecs, _ = cv2.solvePnPGeneric(tag_points(size_m), np.asarray(corners[i], float),
                                                     camera_matrix, np.zeros(5), flags=cv2.SOLVEPNP_IPPE_SQUARE)
        for rvec, tvec in zip(rvecs[:count], tvecs[:count]):
            camera_from_tag = rigid(np.r_[rvec.ravel(), tvec.ravel()])
            guesses.append(invert(link_poses[i]) @ base_from_camera @ camera_from_tag)
    return guesses


def fit_link(data, link, fit_size=False):
    camera_matrix = np.array(data['camera_matrix'], float)
    poses = usable_poses(data, link)
    if len(poses) < 4:
        raise ValueError(f'{link}: only {len(poses)} poses saw the tag; need at least 4')
    link_poses = [np.array(p['links'][link], float) for p in poses]
    corners = [np.array(p['corners'], float) for p in poses]
    size_m = float(data['tag_size_m'])
    start_camera = np.array(data['base_from_camera_at_capture'], float)
    best = None
    for guess in initial_tag_guesses(camera_matrix, start_camera, link_poses, corners, size_m):
        x0 = np.r_[vector_of(start_camera), vector_of(guess)] if not fit_size else np.r_[vector_of(start_camera), vector_of(guess), 1.]
        result = least_squares(residuals, x0, args=(camera_matrix, link_poses, corners, size_m, fit_size),
                               loss='huber', f_scale=1.0, x_scale='jac', max_nfev=400)
        if best is None or result.cost < best.cost:
            best = result
    plain = residuals(best.x, camera_matrix, link_poses, corners, size_m, fit_size).reshape(-1, 4, 2)
    errors = np.linalg.norm(plain, axis=2)
    return dict(link=link, params=best.x, poses=poses, link_poses=link_poses, corners=corners,
                rms_px=float(np.sqrt(np.mean(errors ** 2))), max_px=float(errors.max()),
                per_pose_px=errors.mean(axis=1).tolist(), fit_size=fit_size)


def leave_one_out_mm(data, fit):
    """Refit without each pose and predict it: error in mm at the tag's distance (honest accuracy)."""
    camera_matrix = np.array(data['camera_matrix'], float)
    size_m = float(data['tag_size_m'])
    out = []
    for i in range(len(fit['poses'])):
        keep = [j for j in range(len(fit['poses'])) if j != i]
        result = least_squares(residuals, fit['params'],
                               args=(camera_matrix, [fit['link_poses'][j] for j in keep],
                                     [fit['corners'][j] for j in keep], size_m, fit['fit_size']),
                               loss='huber', f_scale=1.0, x_scale='jac', max_nfev=200)
        base_from_camera, link_from_tag = rigid(result.x[:6]), rigid(result.x[6:12])
        size = size_m * (result.x[12] if fit['fit_size'] else 1.)
        world = (fit['link_poses'][i] @ link_from_tag @ np.c_[tag_points(size), np.ones(4)].T)[:3].T
        pixels = project(camera_matrix, base_from_camera, world)
        depth = float((invert(base_from_camera) @ np.r_[world.mean(axis=0), 1.])[2])
        pixel_error = float(np.linalg.norm(pixels - fit['corners'][i], axis=1).mean())
        out.append(pixel_error * depth / camera_matrix[0, 0] * 1000)
    return out


def rotation_spread_deg(link_poses, link_from_tag):
    rotations = [Rotation.from_matrix((pose @ link_from_tag)[:3, :3]) for pose in link_poses]
    return max((a.inv() * b).magnitude() for a in rotations for b in rotations) * 180 / math.pi


def solve(data, links=None, fit_size=False):
    links = [links] if isinstance(links, str) else list(links or CANDIDATE_LINKS)
    fits = []
    for link in links:
        try:
            fits.append(fit_link(data, link, fit_size))
        except ValueError as error:
            print('skip', error, file=sys.stderr)
    if not fits:
        raise ValueError('No link could be fitted; record more poses with the tag in view')
    fits.sort(key=lambda f: f['rms_px'])
    best = fits[0]
    base_from_camera, link_from_tag = rigid(best['params'][:6]), rigid(best['params'][6:12])
    old = np.array(data['base_from_camera_at_capture'], float)
    platform = np.array(data.get('reference_point_m', [0.38, 0., 0.04]), float)
    moved = (base_from_camera @ invert(old) @ np.r_[platform, 1.])[:3] - platform
    loo = leave_one_out_mm(data, best)
    spread = rotation_spread_deg(best['link_poses'], link_from_tag)
    problems = []
    if len(best['poses']) < MIN_POSES:
        problems.append(f'only {len(best["poses"])} poses (want {MIN_POSES}+)')
    if spread < MIN_ROTATION_SPREAD_DEG:
        problems.append(f'tag turned only {spread:.0f} degrees across poses (want {MIN_ROTATION_SPREAD_DEG:.0f}+)')
    if best['rms_px'] > MAX_RMS_PX:
        problems.append(f'fit error {best["rms_px"]:.2f} px (want under {MAX_RMS_PX})')
    if float(np.percentile(loo, 95)) > MAX_LOO_P95_MM:
        problems.append(f'held-out error {np.percentile(loo, 95):.1f} mm (want under {MAX_LOO_P95_MM}); '
                        'if this stays high, suspect joint zeros or a loose tag')
    if len(fits) > 1 and fits[1]['rms_px'] < 1.1 * best['rms_px']:
        problems.append(f'cannot tell whether the tag is on {best["link"]} or {fits[1]["link"]}; '
                        'record poses that turn the wrist more')
    return dict(
        format='pinchy.hand_eye_result', version=1, time_unix=time.time(),
        tag_id=data['tag_id'], tag_size_m=data['tag_size_m'],
        fitted_tag_size_m=float(data['tag_size_m'] * best['params'][12]) if fit_size else None,
        tag_link=best['link'], link_from_tag=link_from_tag.tolist(),
        base_from_color_optical=base_from_camera.tolist(),
        previous_base_from_color_optical=old.tolist(),
        poses_used=len(best['poses']), rms_px=best['rms_px'], max_px=best['max_px'],
        leave_one_out_mm=dict(median=float(np.median(loo)), p95=float(np.percentile(loo, 95)), max=float(max(loo))),
        rotation_spread_deg=spread,
        change=dict(camera_origin_mm=float(np.linalg.norm(base_from_camera[:3, 3] - old[:3, 3]) * 1000),
                    camera_turn_deg=float(Rotation.from_matrix(old[:3, :3].T @ base_from_camera[:3, :3]).magnitude() * 180 / math.pi),
                    at_reference_point_mm=(moved * 1000).tolist(), reference_point_m=platform.tolist()),
        links_tried={f['link']: f['rms_px'] for f in fits},
        problems=problems, ok=not problems)


# ---------------------------------------------------------------- joint zeros

ZERO_JOINTS = ('shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll')


class Chain:
    """Forward kinematics of the six arm joints straight from the URDF (no ROS)."""

    def __init__(self, urdf=None):
        import xml.etree.ElementTree as ET
        sys.path.insert(0, str(ROOT / 'src/pinchy_bringup'))
        from pinchy_bringup.control_contract import JOINTS
        root = ET.parse(urdf or ROOT / 'src/pinchy_description/urdf/pinchy_arm.urdf').getroot()
        self.names, self.steps = list(JOINTS), []
        for name in JOINTS:
            joint = root.find(f"joint[@name='{name}']")
            origin = joint.find('origin')
            fixed = np.eye(4)
            fixed[:3, :3] = Rotation.from_euler('xyz', [float(v) for v in origin.get('rpy').split()]).as_matrix()
            fixed[:3, 3] = [float(v) for v in origin.get('xyz').split()]
            self.steps.append((fixed, np.array([float(v) for v in joint.find('axis').get('xyz').split()]),
                               joint.find('child').get('link')))

    def links(self, q):
        pose, out = np.eye(4), {}
        for (fixed, axis, child), angle in zip(self.steps, q):
            turn = np.eye(4)
            turn[:3, :3] = Rotation.from_rotvec(axis * angle).as_matrix()
            pose = pose @ fixed @ turn
            out[child] = pose
        return out

    def joints_of(self, pose_row):
        """Joint angles of a recorded pose: as recorded, or recovered from its link poses."""
        if pose_row.get('joints'):
            return np.array([pose_row['joints'][n] for n in self.names], float)
        want = {k: np.array(v, float) for k, v in pose_row['links'].items()}

        def residual(q):
            have = self.links(q)
            return np.concatenate([np.r_[(have[k][:3, :3] - want[k][:3, :3]).ravel(), (have[k][:3, 3] - want[k][:3, 3]) * 10]
                                   for k in want])
        best = min((least_squares(residual, q0) for q0 in (np.zeros(6), np.r_[0, 1, -1, 0, 0, 0], np.r_[0, -1, 1, 0, 0, 0])),
                   key=lambda r: r.cost)
        if np.max(np.abs(best.fun)) > 1e-5:
            raise ValueError('Recorded link poses do not match this URDF; record joints with the current tool')
        return best.x


def fit_zeros(recordings, link='pen_holder_link', free=ZERO_JOINTS, size_m=None, loo=True):
    """Camera pose, tag-on-link pose and joint zero offsets that best explain every recorded tag view.

    Offsets follow the arm.json convention: true angle = reported angle + offset."""
    chain = Chain()
    columns = [chain.names.index(n) for n in free]
    joints, corners, matrices = [], [], []
    for data in recordings:
        for row in usable_poses(data, link):
            joints.append(chain.joints_of(row))
            corners.append(np.array(row['corners'], float))
            matrices.append(np.array(data['camera_matrix'], float))
    size_m = size_m or float(recordings[0]['tag_size_m'])
    points = np.c_[tag_points(size_m), np.ones(4)].T

    def residual(x, pick, offsets_on):
        camera, tag = rigid(x[:6]), rigid(x[6:12])
        delta = np.zeros(6)
        if offsets_on:
            delta[columns] = x[12:]
        out = []
        for i in pick:
            world = (chain.links(joints[i] + delta)[link] @ tag @ points)[:3].T
            pixels = project(matrices[i], camera, world)
            out.append((pixels - corners[i]).ravel() if pixels is not None else np.full(8, 1e3))
        return np.concatenate(out)

    every = list(range(len(joints)))
    # Start from the plain hand-eye fit of the same poses.
    plain = fit_link(dict(recordings[0], poses=[r for d in recordings for r in usable_poses(d, link)]), link)
    start = plain['params'][:12]

    def fit(pick, offsets_on):
        x0 = np.r_[start, np.zeros(len(columns))] if offsets_on else start
        return least_squares(residual, x0, args=(pick, offsets_on), loss='huber', f_scale=1.0, x_scale='jac', max_nfev=3000)

    results = {}
    for offsets_on in (False, True):
        r = fit(every, offsets_on)
        errors = np.linalg.norm(r.fun.reshape(-1, 2), axis=1)
        entry = dict(rms_px=float(np.sqrt(np.mean(errors ** 2))), max_px=float(errors.max()), x=r.x)
        if offsets_on:
            jac = r.jac
            cov = np.linalg.pinv(jac.T @ jac) * float(np.mean(r.fun ** 2))
            sd = np.sqrt(np.diag(cov))
            corr = cov / np.outer(sd, sd)
            entry.update(offsets_deg={n: float(np.degrees(r.x[12 + k])) for k, n in enumerate(free)},
                         sd_deg={n: float(np.degrees(sd[12 + k])) for k, n in enumerate(free)},
                         worst_correlation={n: float(np.max(np.abs(corr[12 + k, :12]))) for k, n in enumerate(free)})
        if loo:
            held = []
            for i in every:
                rr = fit([j for j in every if j != i], offsets_on)
                e = np.linalg.norm(residual(rr.x, [i], offsets_on).reshape(-1, 2), axis=1)
                held.append(float(np.sqrt(np.mean(e ** 2))))
            entry['held_out_px'] = dict(median=float(np.median(held)), p95=float(np.percentile(held, 95)), max=float(max(held)))
        results['with_zeros' if offsets_on else 'camera_only'] = entry
    ranges = {n: [float(np.degrees(min(q[k] for q in joints))), float(np.degrees(max(q[k] for q in joints)))]
              for k, n in enumerate(chain.names)}
    with_zeros = results['with_zeros']
    delta = np.zeros(6)
    delta[columns] = with_zeros['x'][12:]
    return dict(format='pinchy.joint_zero_fit', version=1, time_unix=time.time(), link=link, poses=len(joints),
                joint_ranges_deg=ranges, free_joints=list(free),
                camera_only={k: v for k, v in results['camera_only'].items() if k != 'x'},
                with_zeros={k: v for k, v in with_zeros.items() if k != 'x'},
                offsets_rad={n: float(delta[chain.names.index(n)]) for n in free},
                base_from_color_optical=rigid(with_zeros['x'][:6]).tolist(),
                link_from_tag=rigid(with_zeros['x'][6:12]).tolist())


def report_zeros(result):
    print(f"{result['poses']} poses; joint ranges (deg): "
          + ', '.join(f"{n} {lo:.0f}..{hi:.0f}" for n, (lo, hi) in result['joint_ranges_deg'].items()))
    for label in ('camera_only', 'with_zeros'):
        r = result[label]
        held = r.get('held_out_px')
        print(f"  {label.replace('_', ' '):12s}: fit {r['rms_px']:.2f} px RMS (max {r['max_px']:.2f})"
              + (f"; held-out median {held['median']:.2f}, 95% {held['p95']:.2f} px" if held else ''))
    w = result['with_zeros']
    for n in result['free_joints']:
        print(f"  {n:14s} zero offset {w['offsets_deg'][n]:+.2f} deg (+- {w['sd_deg'][n]:.2f}); "
              f"worst correlation with camera/tag {w['worst_correlation'][n]:.2f}")


def command_zeros(args):
    recordings = [json.loads(Path(path).read_text()) for path in args.recording]
    result = fit_zeros(recordings, args.link, tuple(args.joints), loo=not args.no_loo)
    result['recording'] = [str(Path(path).resolve()) for path in args.recording]
    report_zeros(result)
    if args.out:
        save(args.out, result)
    return 0


# ---------------------------------------------------------------- ROS helpers (live commands only)

class Live:
    """Read-only listeners plus the motion server's plan/execute/stop. Nothing else is commanded."""

    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import String
        from sensor_msgs.msg import CameraInfo
        from rclpy.qos import QoSProfile, DurabilityPolicy
        import tf2_ros
        import signal
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import JointState
        # Keep ROS alive on Ctrl+C so the handler can still send the motion server's Stop.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        signal.signal(signal.SIGINT, signal.default_int_handler)
        self.rclpy = rclpy
        self.node = Node('pinchy_hand_eye_calibration')
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self.node)
        self.detections = []
        self.camera_matrix = None
        self.status = None
        self.description = None
        self.joints = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(String, '/robot_description', lambda m: setattr(self, 'description', m.data), latched)
        self.node.create_subscription(JointState, '/joint_states', lambda m: setattr(self, 'joints', dict(zip(m.name, m.position))), 5)
        self.node.create_subscription(String, DETECTIONS, lambda m: self.detections.append(json.loads(m.data)), 5)
        self.node.create_subscription(CameraInfo, CAMERA_INFO, self._info, 1)
        self.node.create_subscription(String, '/pinchy_motion/status', lambda m: setattr(self, 'status', json.loads(m.data)),
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _info(self, message):
        self.camera_matrix = np.array(message.k, float).reshape(3, 3)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)

    def wait_for(self, predicate, seconds, what):
        end = time.monotonic() + seconds
        while not predicate():
            if time.monotonic() > end:
                raise RuntimeError('Timed out waiting for ' + what)
            self.rclpy.spin_once(self.node, timeout_sec=0.1)

    def transform(self, parent, child):
        from rclpy.time import Time
        self.wait_for(lambda: self.buffer.can_transform(parent, child, Time()), 10, f'TF {parent} -> {child}')
        t = self.buffer.lookup_transform(parent, child, Time()).transform
        matrix = np.eye(4)
        matrix[:3, :3] = Rotation.from_quat([t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]).as_matrix()
        matrix[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]
        return matrix

    def tag_frames(self, tag_id, seconds):
        self.detections.clear()
        self.spin(seconds)
        frames = []
        for packet in self.detections:
            for tag in packet['tags']:
                if tag['id'] == tag_id and tag.get('hamming', 0) == 0:
                    frames.append(dict(stamp_ns=packet['stamp_ns'], corners=tag['corners'], margin=tag['decision_margin']))
        return frames

    def call(self, future, seconds):
        end = time.monotonic() + seconds
        while not future.done():
            if time.monotonic() > end:
                raise RuntimeError('Motion server did not answer in time')
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
        return future.result()

    def move_to(self, pose, tcp_frame, speed_fraction):
        from geometry_msgs.msg import PoseStamped
        from rclpy.action import ActionClient
        from pinchy_motion_interfaces.srv import PlanPose
        from pinchy_motion_interfaces.action import ExecutePlan
        self.wait_for(lambda: self.status is not None, 8, 'motion server status')
        if not self.status.get('ready'):
            raise RuntimeError('Motion server not ready: ' + str(self.status.get('reason')))
        target = PoseStamped()
        target.header.frame_id = BASE_FRAME
        target.pose.position.x, target.pose.position.y, target.pose.position.z = map(float, pose[:3, 3])
        q = Rotation.from_matrix(pose[:3, :3]).as_quat()
        target.pose.orientation.x, target.pose.orientation.y, target.pose.orientation.z, target.pose.orientation.w = map(float, q)
        planner = self.node.create_client(PlanPose, '/pinchy_motion/plan_pose')
        if not planner.wait_for_service(timeout_sec=5):
            raise RuntimeError('Planning service unavailable')
        plan = self.call(planner.call_async(PlanPose.Request(
            target=target, orientation_mode='full', path_mode='joint',
            velocity_scaling=speed_fraction, acceleration_scaling=speed_fraction)), 120)
        self.node.destroy_client(planner)
        if not plan.success:
            return False, plan.message
        executor = ActionClient(self.node, ExecutePlan, '/pinchy_motion/execute_plan')
        if not executor.wait_for_server(timeout_sec=5):
            raise RuntimeError('Execution action unavailable')
        goal = self.call(executor.send_goal_async(ExecutePlan.Goal(
            plan_id=plan.plan_id, hardware_confirmed=bool(self.status.get('hardware')))), 10)
        if not goal.accepted:
            return False, 'Execution rejected (busy, expired or not authorised)'
        result = self.call(goal.get_result_async(), 180).result
        return bool(result.success), result.message

    def stop(self):
        from std_srvs.srv import Trigger
        client = self.node.create_client(Trigger, '/pinchy_motion/stop')
        if client.wait_for_service(timeout_sec=3):
            return self.call(client.call_async(Trigger.Request()), 10).message
        return 'stop service unavailable'

    def close(self):
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()


def record_pose(live, tag_id, links, seconds):
    """Median tag corners plus link poses, only if the arm held still while recording."""
    before = {name: live.transform(BASE_FRAME, name) for name in links}
    frames = live.tag_frames(tag_id, seconds)
    for _ in range(3):   # the camera stream stalls now and then (Dec 10): wait for frames, not a turned tag
        if live.detections:
            break
        live.spin(2.)
        frames = live.tag_frames(tag_id, seconds)
    after = {name: live.transform(BASE_FRAME, name) for name in links}
    drift = max(np.linalg.norm(before[n][:3, 3] - after[n][:3, 3]) for n in links)
    if drift > 0.0005:  # one encoder tick at full reach is ~0.5 mm
        return None, f'arm moved {drift * 1000:.2f} mm while recording'
    if len(frames) < 5:
        return None, f'tag seen in only {len(frames)} frames'
    stack = np.array([f['corners'] for f in frames], float)
    spread = float(np.max(np.std(stack, axis=0)))
    if spread > 0.6:
        return None, f'tag corners jitter {spread:.2f} px'
    return dict(corners=np.median(stack, axis=0).tolist(), frames=len(frames), corner_jitter_px=spread,
                margin=float(np.median([f['margin'] for f in frames])),
                links={n: after[n].tolist() for n in links},
                joints=dict(live.joints) if live.joints else None), None


# ---------------------------------------------------------------- commands

def command_check(args):
    live = Live()
    try:
        live.wait_for(lambda: live.detections, 10, 'tag detections from the platform tracker')
        live.detections.clear()
        live.spin(3)
        seen = {}
        for packet in live.detections:
            for tag in packet['tags']:
                c = np.array(tag['corners'])
                seen.setdefault(tag['id'], []).append((tag['decision_margin'], np.ptp(c[:, 0]), np.ptp(c[:, 1])))
        print(f'{len(live.detections)} camera frames in 3 s')
        for tag_id, rows in sorted(seen.items()):
            margin, width, height = np.median(np.array(rows), axis=0)
            mark = '  <- hand tag' if tag_id == args.tag_id else ''
            print(f'  tag {tag_id}: seen in {len(rows)} frames, about {width:.0f} x {height:.0f} px, margin {margin:.0f}{mark}')
        if args.tag_id not in seen:
            print(f'Tag {args.tag_id} is not visible. Move the arm so the tag faces the camera, or add light on the arm.')
            return 1
        return 0
    finally:
        live.close()


def command_collect(args):
    live = Live()
    data = None
    try:
        live.wait_for(lambda: live.camera_matrix is not None, 10, 'camera intrinsics from the tracker')
        live.wait_for(lambda: live.status is not None, 10, 'motion server status')
        args.tcp_frame = args.tcp_frame or live.status.get('tcp_frame') or 'pointer_tip'
        live.wait_for(lambda: live.detections, 10, 'tag detections from the platform tracker')
        start, why = record_pose(live, args.tag_id, CANDIDATE_LINKS, 2.)
        if start is None and not args.pan_deg:
            print(f'Tag {args.tag_id} is not clearly visible from the current pose ({why}). Park the arm where the '
                  'camera sees the tag face-on, about mid-workspace, then run collect again.')
            return 1
        seed = live.transform(BASE_FRAME, args.tcp_frame)
        r = args.radius_mm
        bounds = [[a / 1000 for a in (axis if axis else (-r, r))] for axis in (args.dx, args.dy, args.dz)]
        if args.cartesian:
            targets = targets_around(seed, args.poses, r / 1000, args.tilt_deg, bounds)
        else:
            live.wait_for(lambda: live.description and live.joints, 10, 'robot description and joint states')
            joints = dict(live.joints)
            joints['shoulder_pan'] += math.radians(args.pan_deg)
            targets = [pose for pose, _ in joint_space_targets(live.description, joints, args.poses, bounds, args.joint_scale,
                                                                 steps_deg=args.steps_deg)]
            if not args.pan_deg:
                # The planner targets the motion server's TCP; start from the measured tip, not the model's.
                targets[0] = seed
        data = dict(format='pinchy.hand_eye_recording', version=1, time_unix=time.time(),
                    tag_id=args.tag_id, tag_size_m=args.tag_size_mm / 1000, tcp_frame=args.tcp_frame,
                    camera_frame=CAMERA_FRAME, base_frame=BASE_FRAME,
                    camera_matrix=live.camera_matrix.tolist(),
                    base_from_camera_at_capture=live.transform(BASE_FRAME, CAMERA_FRAME).tolist(),
                    reference_point_m=reference_point(), seed_tcp=seed.tolist(), poses=[])
        print(f'{len(targets)} poses, tip within x {bounds[0]}, y {bounds[1]}, z {bounds[2]} m of the current pose '
              + (f'and {args.tilt_deg:g} deg' if args.cartesian else '(joint-space nudges, all reachable by construction)') + '.')
        print('The arm will move on its own. Keep a hand on Stop; Ctrl+C here also stops it.')
        if not args.yes and input('Start? [y/N] ').strip().lower() != 'y':
            return 1
        for index, target in enumerate(targets, 1):
            ok, message = live.move_to(target, args.tcp_frame, args.speed)
            row = dict(index=index, target_tcp=target.tolist(), moved=ok, message=message)
            if ok:
                live.spin(args.settle)
                recorded, why = record_pose(live, args.tag_id, CANDIDATE_LINKS, args.record)
                if recorded:
                    row.update(recorded)
                    row['measured_tcp'] = live.transform(BASE_FRAME, args.tcp_frame).tolist()
                else:
                    row['skipped'] = why
            data['poses'].append(row)
            state = ('recorded' if row.get('corners') else 'skipped: ' + row.get('skipped', message)) if ok else 'not reachable: ' + message
            print(f'  pose {index}/{len(targets)}: {state}')
            save(args.out, data)
        print('Returning to the starting pose.')
        live.move_to(seed, args.tcp_frame, args.speed)
        good = sum(1 for p in data['poses'] if p.get('corners'))
        print(f'{good} usable poses saved to {args.out}')
        return 0 if good >= MIN_POSES else 1
    except KeyboardInterrupt:
        print('\nStopping: ' + live.stop())
        return 130
    finally:
        if data is not None:
            save(args.out, data)
        live.close()


def command_solve(args):
    data = merge([json.loads(Path(path).read_text()) for path in args.recording])
    result = solve(data, args.link, args.fit_size)
    result['recording'] = [str(Path(path).resolve()) for path in args.recording]
    report(result)
    if args.out:
        save(args.out, result)
    return 0 if result['ok'] else 2


def command_apply(args):
    result = json.loads(Path(args.result).read_text())
    if result.get('format') != 'pinchy.hand_eye_result':
        raise ValueError('Not a hand-eye result file')
    if not result['ok'] and not args.force:
        raise ValueError('The fit did not pass its checks: ' + '; '.join(result['problems']) + ' (use --force to install anyway)')
    pose = np.array(result['base_from_color_optical'], float)
    if pose.shape != (4, 4) or not np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-9):
        raise ValueError('Fitted camera pose is not a rigid transform')
    stamp = time.strftime('%Y%m%dT%H%M%S')
    backups = CALIBRATION / 'backups'
    backups.mkdir(exist_ok=True)
    extrinsics = CALIBRATION / 'camera_extrinsics.json'
    urdf = ROOT / 'src/pinchy_description/urdf/pinchy_arm.urdf'
    extrinsics_backup = backups / f'camera_extrinsics-before-hand-eye-{stamp}.json'
    urdf_backup = backups / f'pinchy_arm-before-hand-eye-{stamp}.urdf'
    extrinsics_backup.write_bytes(extrinsics.read_bytes())
    urdf_backup.write_bytes(urdf.read_bytes())
    profile = json.loads(extrinsics.read_text())
    profile.update(
        enabled=True, mode='rigid_camera_pose', frame=BASE_FRAME,
        base_from_color_optical=pose.tolist(),
        method='hand_eye_apriltag',
        source=result.get('source') or (f'Eye-to-hand fit: tag {result["tag_id"]} on {result["tag_link"]}, {result["poses_used"]} arm poses, '
                f'{result["rms_px"]:.2f} px RMS, held-out {result["leave_one_out_mm"]["p95"]:.1f} mm p95'),
        reference_dataset=result.get('recording'),
        validation=dict(rms_px=result['rms_px'], leave_one_out_mm=result['leave_one_out_mm'],
                        rotation_spread_deg=result['rotation_spread_deg'], tag_link=result['tag_link'],
                        link_from_tag=result['link_from_tag']),
        workspace_validation_mm=result['leave_one_out_mm']['p95'],
        sensor_height_held_fixed=False, physical_contact_qualification=False,
        previous_profile=str(extrinsics_backup.relative_to(ROOT)))
    for stale in ('additional_validations',):
        profile.pop(stale, None)
    extrinsics.write_text(json.dumps(profile, indent=2, allow_nan=False) + '\n')
    try:
        run([sys.executable, str(ROOT / 'tools/build_arm_model.py')])
        run([sys.executable, str(ROOT / 'tools/migrate_camera_references.py'), '--before', str(urdf_backup), '--apply'])
    except Exception:
        extrinsics.write_bytes(extrinsics_backup.read_bytes())
        urdf.write_bytes(urdf_backup.read_bytes())
        print('Restored the previous camera pose and model.', file=sys.stderr)
        raise
    sys.path.insert(0, str(ROOT / 'src/pinchy_motion'))
    from pinchy_motion import face_touch_off
    if face_touch_off.set_enabled(False):
        print('Turned off the old touch-off offset (it was measured against the old camera pose; still saved).')
    print('Installed. Restart the robot stack at a safe moment so the camera pose loads, then run')
    print('  python3 tools/hand_eye_calibration.py platform-height --apply')
    return 0


def command_apply_zeros(args):
    """Install a joint zero fit: arm.json zero ticks, the taught rack joints moved with them (same
    physical poses), the camera pose fitted together with the zeros. Backs everything up first."""
    result = json.loads(Path(args.result).read_text())
    if result.get('format') != 'pinchy.joint_zero_fit':
        raise ValueError('Not a joint zero fit (run zeros --out first)')
    w, c = result['with_zeros'], result['camera_only']
    problems = []
    if 'held_out_px' not in w:
        problems.append('no held-out check (rerun zeros without --no-loo)')
    elif w['held_out_px']['p95'] > 0.8 * c['held_out_px']['p95']:
        problems.append(f"held-out error only {c['held_out_px']['p95']:.2f} -> {w['held_out_px']['p95']:.2f} px (95%): zeros barely help")
    for name, sd in w['sd_deg'].items():
        if sd > 0.5:
            problems.append(f'{name} offset uncertain (+- {sd:.2f} deg)')
        if abs(w['offsets_deg'][name]) > 10:
            problems.append(f'{name} offset {w["offsets_deg"][name]:+.1f} deg is over 10 deg; recalibrate that joint by hand')
    if problems and not args.force:
        raise ValueError('Not installing: ' + '; '.join(problems) + ' (--force to install anyway)')
    sys.path.insert(0, str(ROOT / 'src/pinchy_bringup'))
    from pinchy_bringup.control_contract import JOINTS
    tick = 2 * math.pi / 4096
    stamp = time.strftime('%Y%m%dT%H%M%S')
    backups = CALIBRATION / 'backups'
    backups.mkdir(exist_ok=True)
    files = {n: CALIBRATION / f'{n}.json' for n in ('arm', 'rack_teaching', 'pickup_transit', 'table_plane', 'camera_extrinsics')}
    files['urdf'] = ROOT / 'src/pinchy_description/urdf/pinchy_arm.urdf'
    saved = {n: backups / f'{n}-before-joint-zeros-{stamp}{path.suffix}' for n, path in files.items()}
    for n, path in files.items():
        saved[n].write_bytes(path.read_bytes())

    def restore():
        for n, path in files.items():
            path.write_bytes(saved[n].read_bytes())
        print('Restored arm.json, rack teaching, pickup transit, table plane, camera pose and model.', file=sys.stderr)
    # 1. The camera pose fitted together with these zeros, installed while the old zeros still match
    #    every taught reference (the camera migration checks that).
    camera = dict(format='pinchy.hand_eye_result', version=1, ok=True, problems=[], tag_id=34, tag_link=result['link'],
                  poses_used=result['poses'], rms_px=w['rms_px'], leave_one_out_mm=dict(median=0., p95=0., max=0.),
                  rotation_spread_deg=0., link_from_tag=result['link_from_tag'],
                  base_from_color_optical=result['base_from_color_optical'], recording=result.get('recording'),
                  source=(f"Eye-to-hand fit with joint zeros: tag 34 on {result['link']}, {result['poses']} arm poses, "
                          f"{w['rms_px']:.2f} px RMS" + (f", held-out {w['held_out_px']['p95']:.2f} px p95" if 'held_out_px' in w else '')))
    camera_path = backups / f'hand-eye-with-joint-zeros-{stamp}.json'
    save(camera_path, camera)
    try:
        command_apply(argparse.Namespace(result=str(camera_path), force=True))
    except Exception:
        restore()
        raise
    try:
        _apply_zero_ticks(result, files, saved, stamp, tick, JOINTS)
    except Exception:
        restore()
        raise
    print('Restart the robot stack (zeros load at startup), then refresh the rack cache:')
    print('  python3 tools/cache_rack_poses.py --model src/pinchy_description/urdf/pinchy_arm.urdf --save')
    return 0


def _apply_zero_ticks(result, files, saved, stamp, tick, JOINTS):
    w, c = result['with_zeros'], result['camera_only']
    arm = json.loads(files['arm'].read_text())
    delta = np.zeros(6)   # applied offsets (rad), after rounding to whole ticks
    changes = {}
    for name, offset in result['offsets_rad'].items():
        joint = arm['joints'][name]
        d = joint['direction']
        old = joint['zero_tick']
        new = int(round(old - offset / (d * tick)))
        applied = (old - new) * d * tick
        delta[JOINTS.index(name)] = applied
        entry = dict(old_zero_tick=old, new_zero_tick=new, offset_deg=math.degrees(applied),
                     previous_bounds={k: joint[k] for k in ('min_tick', 'max_tick', 'min_radians', 'max_radians')})
        if joint.get('unwrapped'):
            # Native multi-turn wrist: keep the reviewed +-200 deg software interval, shift its ticks.
            shift = new - old
            joint.update(min_tick=joint['min_tick'] + shift, max_tick=joint['max_tick'] + shift)
            if joint['min_tick'] < -32767 or joint['max_tick'] > 32767:
                raise ValueError('Wrist native counter cannot hold the shifted interval')
        else:
            # Keep the measured physical endpoints, narrowed to the URDF limits (as calibrate.adjust_zero).
            import xml.etree.ElementTree as ET
            limit = ET.parse(ROOT / 'src/pinchy_description/urdf/pinchy_arm.urdf').getroot().find(f"joint[@name='{name}']/limit")
            cad = [new + d * float(limit.get(side)) / tick for side in ('lower', 'upper')]
            low, high = max(joint['min_tick'], math.ceil(min(cad))), min(joint['max_tick'], math.floor(max(cad)))
            if not low < new < high:
                raise ValueError(f'{name}: new zero falls outside its physical travel')
            angles = sorted(d * (k - new) * tick for k in (low, high))
            joint.update(min_tick=low, max_tick=high, min_radians=angles[0], max_radians=angles[1])
        joint['zero_tick'] = new
        entry['new_bounds'] = {k: joint[k] for k in ('min_tick', 'max_tick', 'min_radians', 'max_radians')}
        changes[name] = entry
    arm.setdefault('encoder_reference_rebases', []).append(dict(
        at=time.strftime('%Y-%m-%dT%H:%M:%S%z'), method='hand_eye_joint_zero_fit', joints=changes,
        fit=dict(poses=result['poses'], recording=result.get('recording'), camera_only=c, with_zeros=w),
        unobservable=['shoulder_pan', 'pen_pitch'], motor_commands_sent=False,
        backup=str(saved['arm'].relative_to(ROOT))))
    arm['updated_at'] = time.strftime('%Y-%m-%dT%H:%M:%S%z')
    # Taught rack poses were physical: the same pose now reads q + delta.
    rack = json.loads(files['rack_teaching'].read_text())
    moved = 0
    for holder in rack['holders'].values():
        if holder.get('joint_order') and list(holder['joint_order']) != list(JOINTS):
            raise ValueError('Unexpected rack joint order')
        for group in ('snapshots', 'fine_teach'):
            for snap in (holder.get(group) or {}).values():
                if isinstance(snap, dict) and snap.get('joint_radians'):
                    snap['joint_radians'] = (np.array(snap['joint_radians']) + delta).tolist()
                    moved += 1
        holder['joint_zero_migration'] = dict(at=stamp, offsets_deg=np.degrees(delta).tolist(), same_physical_poses=True)
    transit = json.loads(files['pickup_transit'].read_text())
    transit['staging_joint_deg'] = (np.array(transit['staging_joint_deg']) + np.degrees(delta)).tolist()
    for pose in transit.get('rack_joint_poses', {}).values():
        if 'joint_deg' in pose:
            pose['joint_deg'] = (np.array(pose['joint_deg']) + np.degrees(delta)).tolist()
            pose['joint_zero_migration'] = stamp
    # 2. Table plane: its touches were taught on Nov 30 and never migrated through the Dec 7-8 zero
    #    changes, so refitting them is not trustworthy. The owner chose (Dec 10) to keep the fitted
    #    plane under the new model signature; the box-corner touches measure the table again.
    sys.path.insert(0, str(ROOT / 'src/pinchy_motion'))
    sys.path.insert(0, str(ROOT / 'tools'))
    from table_limit_compatibility import calibrated
    from pinchy_motion.table_plane import model_signature, validate
    new_model = calibrated(files['urdf'].read_text(), arm)
    table = json.loads(files['table_plane'].read_text())
    table['model_signature'] = model_signature(new_model)
    table.setdefault('encoder_reference_migrations', []).append(dict(
        at=stamp, reason='Hand-eye joint zero fit; owner chose on 2026-12-10 to keep the fitted plane (robot base rests on the table); re-measure by touching',
        review_status='owner_accepted_reuse_2026_12_10',
        joint_zero_changes={n: dict(old_zero_tick=e['old_zero_tick'], new_zero_tick=e['new_zero_tick']) for n, e in changes.items()},
        samples_and_fit_unchanged=True, physical_remeasurement_performed=False,
        backup=str(saved['table_plane'].relative_to(ROOT))))
    validate(table, new_model)
    signature = model_signature(new_model)
    for holder in rack['holders'].values():
        holder['model_signature'] = signature
    files['arm'].write_text(json.dumps(arm, indent=2) + '\n')
    files['rack_teaching'].write_text(json.dumps(rack, indent=2) + '\n')
    files['pickup_transit'].write_text(json.dumps(transit, indent=2) + '\n')
    files['table_plane'].write_text(json.dumps(table, indent=2, allow_nan=False) + '\n')
    print('Joint zeros changed: ' + ', '.join(f"{n} {e['old_zero_tick']} -> {e['new_zero_tick']} ({e['offset_deg']:+.2f} deg)" for n, e in changes.items()))
    print(f'{moved} taught rack poses and the cached pickup joints moved with them (same physical poses).')
    print('Table plane kept as fitted (new model signature); re-measure it by touching.')


def command_platform_height(args):
    sys.path.insert(0, str(ROOT / 'src/pinchy_perception'))
    import yaml
    from pinchy_perception.platform import Layout, estimate
    layout_path = Path(args.layout)
    text = layout_path.read_text()
    data = yaml.safe_load(text)
    data['orientation_constraint']['enabled'] = False
    data['position_constraint']['enabled'] = False
    layout = Layout(data)
    live = Live()
    try:
        live.wait_for(lambda: live.camera_matrix is not None, 10, 'camera intrinsics from the tracker')
        if args.camera:
            base_from_camera = np.array(json.loads(Path(args.camera).read_text())['base_from_color_optical'], float)
        else:
            base_from_camera = live.transform(BASE_FRAME, CAMERA_FRAME)
        live.detections.clear()
        live.spin(args.seconds)
        tops = []
        for packet in live.detections:
            try:
                fit = estimate(layout, packet['tags'], live.camera_matrix)
            except ValueError:
                continue
            tops.append(base_from_camera @ np.asarray(fit['transform'], float))
    finally:
        live.close()
    if len(tops) < 10:
        raise RuntimeError(f'Only {len(tops)} platform fits in {args.seconds:g} s; is the platform in view?')
    z = np.array([t[2, 3] for t in tops])
    tilt = np.array([math.degrees(math.acos(np.clip(t[2, 2], -1, 1))) for t in tops])
    print(f'{len(tops)} frames: platform top z = {np.median(z) * 1000:.1f} mm '
          f'(spread {np.std(z) * 1000:.1f} mm), tilt {np.median(tilt):.1f} deg; '
          f'tracker currently assumes {data["position_constraint"]["height_m"] * 1000:.1f} mm')
    if args.apply:
        old = data['position_constraint']['height_m']
        stamp = time.strftime('%Y%m%dT%H%M%S')
        line = f'height_m: {old!r}'
        if text.count(line) != 1:
            raise RuntimeError(f'Could not find a single "{line}" line in {layout_path}; edit it by hand')
        (CALIBRATION / 'backups' / f'platform_tags-before-height-{stamp}.yaml').write_text(text)
        layout_path.write_text(text.replace(line, f'height_m: {float(np.median(z))!r}', 1))
        print('Saved; restart the platform tracker to use it.')
    return 0


# ---------------------------------------------------------------- small helpers

def reference_point():
    try:
        setup = json.loads((CALIBRATION / 'drawing_setup.json').read_text())
        return list(setup['platform']['top_center_m'])
    except Exception:
        return [0.38, 0., 0.04]


def merge(recordings):
    """Pool the poses of several recordings made with the same tag, camera and starting calibration."""
    first = recordings[0]
    for other in recordings[1:]:
        if (other['tag_id'] != first['tag_id'] or abs(other['tag_size_m'] - first['tag_size_m']) > 1e-9
                or not np.allclose(other['camera_matrix'], first['camera_matrix'], atol=1e-6)
                or not np.allclose(other['base_from_camera_at_capture'], first['base_from_camera_at_capture'], atol=1e-9)):
            raise ValueError('Recordings differ in tag, tag size, camera intrinsics or loaded camera pose; cannot pool them')
    return dict(first, poses=[pose for recording in recordings for pose in recording['poses']])


def save(path, data):
    Path(path).write_text(json.dumps(data, indent=1, allow_nan=False) + '\n')


def run(command):
    import os
    print('$ ' + ' '.join(command))
    # The model tools import pinchy_motion/pinchy_perception; use this checkout's sources.
    paths = [str(ROOT / 'src' / package) for package in ('pinchy_motion', 'pinchy_perception')]
    environment = dict(os.environ, PYTHONPATH=os.pathsep.join(paths + [os.environ.get('PYTHONPATH', '')]))
    subprocess.run(command, check=True, cwd=ROOT, env=environment)


def report(result):
    print(f'Tag {result["tag_id"]} sits on {result["tag_link"]} (fit error per link, px: '
          + ', '.join(f'{k} {v:.2f}' for k, v in result['links_tried'].items()) + ')')
    print(f'{result["poses_used"]} poses, fit error {result["rms_px"]:.2f} px RMS (max {result["max_px"]:.2f}), '
          f'tag turned {result["rotation_spread_deg"]:.0f} deg across poses')
    loo = result['leave_one_out_mm']
    print(f'Held-out accuracy: median {loo["median"]:.1f} mm, 95% {loo["p95"]:.1f} mm, worst {loo["max"]:.1f} mm')
    if result.get('fitted_tag_size_m'):
        print(f'Tag size from the fit: {result["fitted_tag_size_m"] * 1000:.1f} mm (you entered {result["tag_size_m"] * 1000:.1f})')
    change = result['change']
    shift = change['at_reference_point_mm']
    print(f'Camera moved {change["camera_origin_mm"]:.1f} mm and turned {change["camera_turn_deg"]:.2f} deg versus the current calibration;')
    print(f'at the platform that shifts what the camera reports by x {shift[0]:+.1f}, y {shift[1]:+.1f}, z {shift[2]:+.1f} mm')
    print('OK to apply.' if result['ok'] else 'NOT ready: ' + '; '.join(result['problems']))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)
    check = sub.add_parser('check', help='Which tags the camera sees now')
    check.add_argument('--tag-id', type=int, required=True)
    collect = sub.add_parser('collect', help='Move through poses and record the hand tag')
    collect.add_argument('--tag-id', type=int, required=True)
    collect.add_argument('--tag-size-mm', type=float, required=True, help='Side of the black square, measured')
    collect.add_argument('--out', required=True)
    collect.add_argument('--poses', type=int, default=20)
    collect.add_argument('--radius-mm', type=float, default=50., help='Default +- range on each axis')
    for axis in 'xyz':
        collect.add_argument('--d' + axis, type=float, nargs=2, metavar=('LO', 'HI'),
                             help=f'Range of {axis} offsets in mm (base frame); keeps poses away from objects')
    collect.add_argument('--tilt-deg', type=float, default=20.)
    collect.add_argument('--speed', type=float, default=0.3, help='Fraction of the session joint speed cap')
    collect.add_argument('--settle', type=float, default=1.0, help='Seconds to wait after each move')
    collect.add_argument('--record', type=float, default=1.5, help='Seconds of camera frames per pose')
    collect.add_argument('--tcp-frame', help="Default: the motion server's active TCP")
    collect.add_argument('--joint-scale', type=float, default=1., help='Scale the per-joint nudges (JOINT_STEP_DEG)')
    collect.add_argument('--steps-deg', type=float, nargs=6, metavar='DEG',
                         help='Per-joint +- nudges, pan lift elbow wrist_flex wrist_roll pen_pitch (replaces JOINT_STEP_DEG); '
                              'for joint zeros swing lift/elbow/wrist_flex wide and roll/pen pitch little, so the tag stays in view')
    collect.add_argument('--pan-deg', type=float, default=0.,
                         help='Turn the base this far first and sample around there (covers more of the workspace)')
    collect.add_argument('--cartesian', action='store_true',
                         help='Sample tool poses directly instead (many are unreachable on this arm)')
    collect.add_argument('--yes', action='store_true', help='Do not ask before moving')
    solve_parser = sub.add_parser('solve', help='Fit the camera pose from a recording')
    solve_parser.add_argument('recording', nargs='+', help='One or more recordings of the same tag and camera')
    solve_parser.add_argument('--link', choices=CANDIDATE_LINKS, help='Default: try each and keep the best')
    solve_parser.add_argument('--fit-size', action='store_true', help='Also fit the tag size (a cross-check)')
    solve_parser.add_argument('--out')
    apply = sub.add_parser('apply', help='Install a fitted camera pose')
    apply.add_argument('result')
    apply.add_argument('--force', action='store_true')
    zeros = sub.add_parser('zeros', help='Fit joint zero offsets with the camera and tag pose')
    zeros.add_argument('recording', nargs='+')
    zeros.add_argument('--link', default='pen_holder_link')
    zeros.add_argument('--joints', nargs='+', default=list(ZERO_JOINTS))
    zeros.add_argument('--no-loo', action='store_true', help='Skip the slow held-out check')
    zeros.add_argument('--out')
    apply_zeros = sub.add_parser('apply-zeros', help='Install a joint zero fit (arm.json, rack joints, camera pose)')
    apply_zeros.add_argument('result')
    apply_zeros.add_argument('--force', action='store_true')
    height = sub.add_parser('platform-height', help='Measure the platform top height with the camera')
    height.add_argument('--camera', help='Use the camera pose from this result file instead of the live one')
    height.add_argument('--layout', default=str(CALIBRATION / 'platform_tags.yaml'))
    height.add_argument('--seconds', type=float, default=5.)
    height.add_argument('--apply', action='store_true')
    args = parser.parse_args()
    handlers = dict(check=command_check, collect=command_collect, solve=command_solve, zeros=command_zeros, **{'apply-zeros': command_apply_zeros},
                    apply=command_apply, **{'platform-height': command_platform_height})
    return handlers[args.command](args)


if __name__ == '__main__':
    sys.exit(main())
