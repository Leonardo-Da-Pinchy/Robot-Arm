#!/usr/bin/env python3
"""Corner demo: place the mounted object's face from the camera alone, then barely touch its 4 corners.

Proves (or disproves) the camera + arm calibration without any pen touch-off: the face comes
from the live platform tracker (platform_pose_base) with the touch-off offset left out, and the
pen creeps in near each corner (face_check.CornerCheck: stops at the first touch, holds, backs
out). For each corner it prints how far from the camera's face the pen found the paper, along
the face normal (+ = the paper was nearer the pen than the camera said).

Nothing is saved. Needs the normal motion application with --platform-tracking, the pen in the
hand, the mounted object (drawing_setup.json) on the platform, and a hand near Stop.

  python3 tools/corner_demo.py                # camera placement, no offset
  python3 tools/corner_demo.py --saved        # the saved placement instead (with any offset)
  python3 tools/corner_demo.py --dry-run      # print the corners, do not move
  python3 tools/corner_demo.py --box          # touch the table at the 4 bottom corners of the 0.4 m working box

--box: the designated working region (docs/cartesian_control.md) spans X 104.6-504.6 mm,
Y -200..200 mm, Z 0-400 mm in base_link. At each bottom corner the pen is tilted as needed to
reach (straight down first, then leaning up to 65 deg: inward at the near corners, outward at the far ones), moves 30 mm back along its own
axis, creeps in along it until the pen sensor reads a touch, and backs out. The printed contact
is where the arm's model puts the pen tip: X/Y should land on the box corner, Z is the table
height there.
"""
import argparse
from pathlib import Path
import json
import sys
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--saved', action='store_true', help='Use the saved drawing setup placement instead of the camera')
    parser.add_argument('--patch', help='Face to touch (default: the first enabled face of the mounted object)')
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--box', action='store_true', help='Touch the table at the 4 bottom corners of the 0.4 m working box')
    parser.add_argument('--only', nargs='+', choices=['far-right', 'far-left', 'near-right', 'near-left'],
                        help='With --box: just these corners')
    parser.add_argument('--platform-top', action='store_true', help='Corners of the platform top (15 mm in from its rounded edges) instead of the object face')
    parser.add_argument('--home', action='store_true', help='Lift the pen 40 mm straight up, then go to the all-zero joint pose')
    parser.add_argument('--probe', action='store_true',
                        help='With --box: creep down until the pen sensor feels the table instead of going to the saved table plane')
    parser.add_argument('--yes', action='store_true', help='Do not ask before moving')
    args = parser.parse_args()

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.action import ActionClient
    from geometry_msgs.msg import PoseStamped
    from scipy.spatial.transform import Rotation
    from pinchy_motion_interfaces.srv import PlanPose
    from pinchy_motion_interfaces.action import ExecutePlan
    from pinchy_motion import face_touch_off as touch, face_check as check
    from pinchy_motion.fine_teach import Session
    from pinchy_motion.drawing_surfaces import read_setup, default_setup_path, PATCHES
    from pinchy_motion.platform_setup import average_pose, updated_setup

    rclpy.init()
    node = rclpy.create_node('pinchy_corner_demo')
    session = Session(node)
    watch = check.ForceWatch(node)
    poses = []

    def on_pose(m):
        if m.header.frame_id != 'base_link':
            return
        t = np.eye(4)
        q = m.pose.orientation
        t[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        t[:3, 3] = [m.pose.position.x, m.pose.position.y, m.pose.position.z]
        poses.append((time.monotonic(), t))
    node.create_subscription(PoseStamped, '/pinchy_perception/platform_pose_base', on_pose, 10)
    from std_msgs.msg import String
    from sensor_msgs.msg import CameraInfo
    packets, camera = [], {}
    node.create_subscription(String, '/pinchy_perception/detections', lambda m: packets.append((time.monotonic(), json.loads(m.data))), 10)
    node.create_subscription(CameraInfo, '/pinchy_perception/camera_info', lambda m: camera.update(K=np.array(m.k, float).reshape(3, 3)), 1)
    planner = node.create_client(PlanPose, '/pinchy_motion/plan_pose')
    executor_client = ActionClient(node, ExecutePlan, '/pinchy_motion/execute_plan')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    stop = threading.Event()

    def wait(future, seconds):
        session.wait(future, seconds)
        return future.result()

    def move_to(point, normal, modes=('tool_axis', 'position'), R=None, path_mode=''):
        """Planned move (motion server) to `point` with the pen pointing along -normal."""
        if R is None:
            z = -np.asarray(normal, float)
            x = np.cross([0., 1., 0.], z)
            x /= np.linalg.norm(x)
            R = np.column_stack([x, np.cross(z, x), z])
        target = PoseStamped()
        target.header.frame_id = 'base_link'
        target.pose.position.x, target.pose.position.y, target.pose.position.z = (float(c) for c in point)
        qx, qy, qz, qw = Rotation.from_matrix(R).as_quat()
        target.pose.orientation.x, target.pose.orientation.y, target.pose.orientation.z, target.pose.orientation.w = map(float, (qx, qy, qz, qw))
        message = ''
        for mode in modes:
            result = wait(planner.call_async(PlanPose.Request(target=target, velocity_scaling=.25, acceleration_scaling=.25,
                                                               orientation_mode=mode, path_mode=path_mode)), 90.)
            if result.success:
                break
            message = result.message
        else:
            raise ValueError('Could not plan a move near that corner: ' + message)
        with session.lock:
            hardware = bool(session.status.get('hardware'))
        handle = wait(executor_client.send_goal_async(ExecutePlan.Goal(plan_id=result.plan_id, hardware_confirmed=hardware)), 5.)
        if not handle.accepted:
            raise ValueError('The robot refused the move')
        done = wait(handle.get_result_async(), 120.)
        if not done.result.success:
            if 'goal_time_tolerance' not in done.result.message:
                raise ValueError('Move did not finish: ' + done.result.message)
            print('    (the arm settled slowly at the end of the move; waiting for it)')
            time.sleep(2.)
        time.sleep(.4)

    try:
        deadline = time.monotonic() + 15
        while (not planner.service_is_ready() or not executor_client.server_is_ready() or not session.model) and time.monotonic() < deadline:
            time.sleep(.1)
        if args.home:
            from pinchy_bringup.control_contract import JOINTS
            from pinchy_motion.geometry import forward_kinematics
            runner = check.CornerCheck(session, watch, stop)
            until = time.monotonic() + 10
            while session.blocked() and time.monotonic() < until:
                time.sleep(.2)
            try:
                runner.line(np.array([0., 0., .04]), check.RETREAT_M_S, .002)
            except ValueError as error:
                if 'goal_time_tolerance' not in str(error):
                    raise
                time.sleep(2.)       # the shoulder settles slowly; the controller holds the goal
            zero = forward_kinematics(session.root(), {n: 0. for n in JOINTS}, 'pointer_tip')
            move_to(zero[:3, 3], -zero[:3, 2], modes=('full',), R=zero[:3, :3], path_mode='joint')
            q, _ = session.state()
            print('At the zero pose; joints (deg):', np.round(np.degrees(q), 1).tolist())
            return 0
        if args.box:
            return box_corners(args, session, watch, stop, move_to, check)
        setup = read_setup(default_setup_path())
        patch = args.patch or next(p for p in setup['enabled_patches'] if PATCHES[p]['object'] == setup['mounted']['object'])
        if args.saved:
            how = 'saved placement: ' + str(setup['platform'].get('source', ''))
        else:
            time.sleep(3.)
            samples = [t for at, t in poses if time.monotonic() - at < 3.]
            if len(samples) < 5:
                # The tracker rejects its constrained fit (its assumed platform height is off): fit the
                # platform freely from the raw tag detections and the installed camera pose instead.
                samples = free_platform_fits([d for at, d in packets if time.monotonic() - at < 3.], camera.get('K'))
            xyz, yaw, spread, yaw_spread = average_pose(samples)
            saved = setup['platform']
            setup = updated_setup(setup, setup['mounted']['object'], setup['mounted']['seating_yaw_deg'], xyz, yaw,
                                  'camera only (corner demo, not saved)')
            how = (f'camera only, {len(samples)} poses (spread {spread * 1000:.1f} mm, {yaw_spread:.2f} deg); saved placement is '
                   f'{np.round((np.array(saved["top_center_m"]) - xyz) * 1000, 1).tolist()} mm, '
                   f'{saved["yaw_deg"] - yaw:+.2f} deg from it')
        if args.platform_top:
            # Flat top of the platform, 15 mm in from each (rounded) edge.
            import yaml
            size = yaml.safe_load((Path(__file__).resolve().parents[1] / 'calibration/platform_tags.yaml').read_text())['rectangular_8']['size_m']
            d = size[0] / 2 - .015
            yaw = np.radians(setup['platform']['yaw_deg'])
            Rz = np.array([[np.cos(yaw), -np.sin(yaw), 0.], [np.sin(yaw), np.cos(yaw), 0.], [0., 0., 1.]])
            centre = np.asarray(setup['platform']['top_center_m'], float)
            points = [centre + Rz @ np.array([sx * d, sy * d, 0.]) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            n = np.array([0., 0., 1.])
            patch = 'platform top'
        else:
            corners = touch.modeled_corners(setup, patch)
            _, u, v, _ = touch.face_frame(patch)
            R = touch.object_pose(setup)[:3, :3]
            u, v = R @ u, R @ v
            n = np.cross(u, v)
            n /= np.linalg.norm(n)
            points = check.probe_points(corners, u, v)
        print(f'Face {patch} from {how}')
        for name, p in zip(touch.CORNER_NAMES, points):
            print(f'  {name:12s} probe at {np.round(np.asarray(p) * 1000, 1).tolist()} mm')
        if args.platform_top and not args.dry_run:
            return box_corners(args, session, watch, stop, move_to, check,
                               [(name, (p[0], p[1]), p[2]) for name, p in zip(touch.CORNER_NAMES, points)])
        if args.dry_run:
            return 0
        if not args.yes and input('Move the arm and touch the 4 corners? [y/N] ').strip().lower() != 'y':
            return 1
        with session.lock:
            nominal = (session.status.get('force_sensor') or {}).get('nominal_excitation_v')
        runner = check.CornerCheck(session, watch, stop,
                                   report=lambda r: print(f"  {r['name']:12s} " + (f"paper {r['offset_m'] * 1000:+.1f} mm from the camera's face"
                                                                                   + (' (touched on the way in)' if r.get('early') else '')
                                                                                   if r.get('offset_m') is not None else r.get('error', '?'))))
        if args.probe:
            results = runner.run(points, n, touch.CORNER_NAMES, lambda p: move_to(p, n), nominal)
            text, ok, mean = check.summary(results)
            print(text)
            move_to(np.mean(points, axis=0) + n * .06, n)
            return 0 if ok else 2
        # Exactly onto each modelled corner along the face normal, hold, lift. No searching; the pen
        # sensor keeps only its hard-press stop.
        check.TOUCH_DROP_V = 1e9
        for name, p in zip(touch.CORNER_NAMES, points):
            p = np.asarray(p, float)
            try:
                move_to(p + n * .03, n)
                runner.line(p - runner.tip(), check.APPROACH_M_S, .001, watch.settled())
                tip = runner.tip()
                print(f'  {name:12s} pen on the modelled corner {np.round(tip * 1000, 1).tolist()} mm; holding 5 s')
                time.sleep(5.)
            except ValueError as error:
                tip = runner.tip()
                print(f'  {name:12s} {error} - pen held {float((tip - p) @ n) * 1000:+.1f} mm off the modelled face')
                if str(error) == 'Stopped':
                    return 1
            try:
                runner.line(p + n * .03 - runner.tip(), check.RETREAT_M_S, .002)
            except ValueError as error:
                if 'goal_time_tolerance' not in str(error):
                    raise
                time.sleep(2.)
        move_to(np.mean(points, axis=0) + n * .06, n)
        return 0
    except KeyboardInterrupt:
        stop.set()
        print('Stopped')
        return 130
    finally:
        node.destroy_node()
        rclpy.shutdown()


def free_platform_fits(packets, K):
    """base_link <- platform for each detection packet, fitted with no height/yaw constraint."""
    import copy
    import yaml
    from pinchy_perception.platform import Layout, estimate
    if K is None:
        raise ValueError('No camera intrinsics from the tracker')
    root = Path(__file__).resolve().parents[1]
    data = copy.deepcopy(yaml.safe_load((root / 'calibration/platform_tags.yaml').read_text()))
    data['orientation_constraint']['enabled'] = False
    data['position_constraint']['enabled'] = False
    layout = Layout(data)
    base_from_camera = np.array(json.loads((root / 'calibration/camera_extrinsics.json').read_text())['base_from_color_optical'], float)
    fits = []
    for packet in packets:
        try:
            fits.append(base_from_camera @ np.asarray(estimate(layout, packet['tags'], K)['transform'], float))
        except ValueError:
            pass
    return fits


BOX_X = (.10463529, .50463529)
BOX_Y = (-.2, .2)


def limit_margin(ik, q):
    """Smallest distance (deg) from any joint to its limit."""
    return float(np.degrees(np.min(np.minimum(np.asarray(q) - ik.lower, ik.upper - np.asarray(q)))))


def blend(runner, check, watch, start, goal, seconds, free=None):
    """Smooth joint-space move start -> goal (both inside the limits, so every point between is too).
    With `free` (V), holds and raises if the pen is pressed far harder than drawing pressure."""
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    pieces = 25
    path = [start + (goal - start) * (k / pieces) for k in range(1, pieces + 1)]
    handle = runner.send(check.timed_goal(list(start), [list(p) for p in path], max(seconds, 1.) / pieces))
    result = handle.get_result_async()
    while not result.done():
        if runner.stop.is_set():
            runner.hold()
            raise ValueError('Stopped')
        if free is not None:
            row = watch.latest()
            if row is not None and row[2] and free - row[4] >= check.ABORT_DROP_V:
                runner.hold()
                raise ValueError(f'Pen pressed {free - row[4]:.2f} V below free air (hard-press stop): held there')
        time.sleep(.004)
    runner.session.handle = None
    outcome = result.result()
    if outcome.status != 4 or outcome.result.error_code != 0:
        message = outcome.result.error_string or f'status {outcome.status}'
        if 'goal_time_tolerance' not in message:
            raise ValueError('Move did not finish cleanly: ' + message)
        time.sleep(2.)            # the shoulder settles slowly; the controller holds the goal


def table_z(x, y):
    """Height of the saved table plane (calibration/table_plane.json) at base x, y."""
    fit = json.loads((Path(__file__).resolve().parents[1] / 'calibration/table_plane.json').read_text())['fit']
    n = np.asarray(fit['normal'], float)
    return -(n[0] * x + n[1] * y + fit['offset_m']) / n[2]


def least_twisted(root, x, y, z=0., back=.03):
    """Joint solutions for hovering 30 mm off the table corner, ranked: wrist roll near 0, base turned
    toward the corner (not round the back), then least pen tilt. Returns (score, tilt, lean, axis, q, R)."""
    from pinchy_bringup.control_contract import JOINTS, model_limits
    from pinchy_motion.geometry import forward_kinematics
    from pinchy_motion.ik import BoundedIK
    ik = BoundedIK(root, model_limits(root))
    pan = -np.arctan2(y, x)              # shoulder_pan turns toward -y for positive angles
    seed = np.radians([np.degrees(pan), 20., -20., 70., 0., 20.])
    out = []
    for sign, lean in ((1., 'outward'), (-1., 'inward')):
        radial = np.array([x, y, 0.]) / np.hypot(x, y) * sign
        for tilt in (0., 20., 35., 50., 65.):
            a = np.radians(tilt)
            axis = np.array([0., 0., -1.]) * np.cos(a) + radial * np.sin(a)
            target = np.eye(4)
            target[:3, :3] = natural(x, y, axis)
            target[:3, 3] = np.array([x, y, z]) - axis * back
            ik.cache = []
            q = ik.search(target, seed, mode='tool_axis', budget=2.)
            if q is None:
                continue
            margin = min(np.degrees(np.minimum(q - ik.lower, ik.upper - q)))
            if margin < 4.:
                continue                      # within 4 deg of a joint limit: a straight move can overshoot it
            score = abs(np.degrees(q[4])) + abs(np.degrees(q[0] - pan)) + tilt * .2
            R = forward_kinematics(root, dict(zip(JOINTS, q)), 'pointer_tip')[:3, :3]
            out.append((score, tilt, lean, axis, np.asarray(q), R))
    return sorted(out, key=lambda o: o[0])


def natural(x, y, axis):
    """Hand orientation the arm reaches without twisting: pen straight down from the zero pose's
    wrist (wrist_flex +90 deg gives pointer_tip = diag(1,-1,-1)), turned to face the corner, then
    tipped the shortest way so the pen points along `axis`."""
    pan = np.arctan2(y, x)
    c, s = np.cos(pan), np.sin(pan)
    R = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]) @ np.diag([1., -1., -1.])
    down = np.array([0., 0., -1.])
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.cross(down, axis)
    if np.linalg.norm(k) > 1e-9:
        R = Rotation.from_rotvec(k / np.linalg.norm(k) * np.arccos(np.clip(down @ axis, -1., 1.))).as_matrix() @ R
    return R


def box_corners(args, session, watch, stop, move_to, check, corners=None):
    surface = 'table'
    if corners is None:
        corners = [('far right', (BOX_X[1], BOX_Y[0])), ('far left', (BOX_X[1], BOX_Y[1])),
                   ('near right', (BOX_X[0], BOX_Y[0])), ('near left', (BOX_X[0], BOX_Y[1]))]
    else:
        surface = 'platform top'
    print(f'Corners on the {surface} (base_link x, y mm): ' + ', '.join(f'{c[0]} ({c[1][0] * 1000:.0f}, {c[1][1] * 1000:.0f})' for c in corners))
    if args.dry_run:
        return 0
    if not args.yes and input('Move the arm and touch the table at each corner? [y/N] ').strip().lower() != 'y':
        return 1
    with session.lock:
        nominal = (session.status.get('force_sensor') or {}).get('nominal_excitation_v')
    runner = check.CornerCheck(session, watch, stop)
    from pinchy_bringup.control_contract import model_limits
    from pinchy_motion.ik import BoundedIK
    ik = BoundedIK(session.root(), model_limits(session.root()))
    plain_line = runner.line

    def line(*a):
        # The shoulder settles slowly in stretched-out poses: the controller aborts after its 1 s goal time
        # while still holding the goal. Wait for it rather than giving up on the corner.
        try:
            return plain_line(*a)
        except ValueError as error:
            if 'goal_time_tolerance' not in str(error):
                raise
            print('    (the arm settled slowly at the end of a straight move; waiting for it)')
            time.sleep(2.)
            return None
    runner.line = line
    results = []
    if args.only:
        corners = [c for c in corners if c[0].replace(' ', '-') in args.only]
    for name, (x, y), *height in corners:
        if stop.is_set():
            break
        point = np.array([x, y, 0.])
        reached = None
        if not args.probe:
            # Go exactly to the corner: planned move to a start point straight above it, then a smooth
            # joint-space blend down onto the point (both ends computed and kept >= 2 deg inside every
            # joint limit, so nothing can creep past a bound), hold, blend back up. No searching for the
            # surface; the pen sensor keeps only its hard-press stop.
            z = height[0] if height else table_z(x, y)
            target = np.array([x, y, z])
            done = False
            # Check offline (fast) which pen pose and start height have a start pose >= 3 deg inside the
            # limits, so the planner is only asked for something reachable.
            starts = []
            for score, tilt, lean, axis, q, R in least_twisted(session.root(), x, y, z, 0.)[:4]:
                for rise in (.05, .04, .03, .02):
                    pose = np.eye(4)
                    pose[:3, :3], pose[:3, 3] = R, target + [0., 0., rise]
                    start = ik.search(pose, q, mode='full', budget=2.)
                    if start is not None and limit_margin(ik, start) >= 3.:
                        starts.append((score, tilt, lean, axis, q, R, rise))
                        break
            why = 'no start pose inside the joint limits' if not starts else ''
            for score, tilt, lean, axis, q, R, rise in starts[:3]:
                for _ in (0,):
                    try:
                        move_to(target + [0., 0., rise], -axis, modes=('full',), R=R, path_mode='joint')
                    except ValueError as error:
                        if str(error).startswith('Could not plan'):
                            why = str(error)
                            continue
                        print(f'  {name:10s} {error}; going on to the next corner')
                        done = True
                        break
                    above = np.asarray(session.state()[0], float)
                    goal = np.eye(4)
                    goal[:3, :3], goal[:3, 3] = R, target
                    down = ik.search(goal, np.asarray(above), mode='full', budget=2.)
                    if down is None or limit_margin(ik, down) < 2. or np.max(np.abs(np.degrees(down - above))) > 45.:
                        print(f'  {name:10s} no smooth way down from {rise * 1000:.0f} mm above; trying another start')
                        continue
                    done = True
                    try:
                        blend(runner, check, watch, above, down, rise / check.APPROACH_M_S, watch.settled())
                        tip = runner.tip()
                        print(f'  {name:10s} pen leaning {lean} {tilt:.0f} deg on the point ({tip[0] * 1000:.1f}, {tip[1] * 1000:.1f}, {tip[2] * 1000:.1f}) mm; holding 5 s')
                        results.append(dict(name=name, pointed_m=tip.tolist(), tilt_deg=tilt, joints_rad=[float(v) for v in down]))
                        time.sleep(5.)
                    except ValueError as error:
                        print(f'  {name:10s} {error}')
                        if str(error) == 'Stopped':
                            return 1
                    blend(runner, check, watch, session.state()[0], above, rise / check.RETREAT_M_S)
                    break
                if done:
                    break
            if not done:
                print(f'  {name:10s} no plan reaches this point ({why[:200]})')
            continue
        options = least_twisted(session.root(), x, y)
        last = 'no joint solution at any tilt or lean'
        for score, tilt, lean, axis, q, R in options[:3]:
            try:
                move_to(point - axis * .03, -axis, modes=('full',), R=R, path_mode='joint')
                reached = (tilt, axis)
                now, _ = session.state()
                print(f'  {name:10s} pen leaning {lean} {tilt:.0f} deg; joints (deg) {np.round(np.degrees(now)).astype(int).tolist()}'
                      f' (chosen {np.round(np.degrees(q)).astype(int).tolist()})')
                break
            except ValueError as error:
                last = str(error)
                if not last.startswith('Could not plan'):
                    raise          # an execution problem is not a reason to try another pose
        if reached is None:
            print(f'  {name:10s} not reachable at any tilt up to 65 deg ({last[:120]})')
            results.append(dict(name=name, error='unreachable'))
            continue
        tilt, axis = reached
        try:
            free = watch.settled()
            if nominal and nominal - free > check.STUCK_WARNING_V:
                print(f'  {name:10s} pen reads {free:.2f} V in the air: spring block stuck; skipped')
                continue
            q = runner.line(point - axis * .012 - runner.tip(), check.APPROACH_M_S, .001, free)
            if q is None:
                q = runner.line(point + axis * .02 - runner.tip(), check.SEARCH_M_S, .0005, free)
            if q is None:
                print(f'  {name:10s} tilt {tilt:.0f} deg: no touch down to 20 mm past the table at z 0')
                results.append(dict(name=name, error='no touch'))
            else:
                contact = runner.tip(q)
                miss = (contact - point) * 1000
                print(f'  {name:10s} tilt {tilt:.0f} deg: pen touched at ({contact[0] * 1000:.1f}, {contact[1] * 1000:.1f}, {contact[2] * 1000:.1f}) mm '
                      f'-> table height {contact[2] * 1000:+.1f} mm there; along the table {np.hypot(*miss[:2]):.1f} mm from the corner')
                results.append(dict(name=name, contact_m=contact.tolist(), tilt_deg=tilt, joints_rad=[float(v) for v in q]))
            runner.line(point - axis * .04 - runner.tip(), check.RETREAT_M_S, .002)
        except ValueError as error:
            print(f'  {name:10s} tilt {tilt:.0f} deg: {error}; going on to the next corner')
            if str(error) == 'Stopped':
                break
    heights = [r['contact_m'][2] * 1000 for r in results if r.get('contact_m')]
    out = Path.home() / 'pinchy_calibration' / time.strftime('box_corners_%Y%m%dT%H%M%S.json')
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps(dict(corners=results), indent=2) + '\n')
    print('Saved', out)
    if heights:
        print(f'Table height from the touches: {np.mean(heights):+.1f} mm (spread {np.ptp(heights):.1f} mm); a flat table and right zeros give nearly the same number at every corner.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
