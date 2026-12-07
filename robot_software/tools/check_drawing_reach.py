#!/usr/bin/python3
"""Which drawing patches can the pen reach at the drawing setup's placement?

Offline, finite IK search only: no ROS, MoveIt, collision checking or motors.
For every patch it mounts that patch's object at the setup's platform pose and
asks the bounded IK solver for the pen tip, pointing into the surface, at a
grid of points 'stand_off' mm off the face. A patch is a candidate for
enabled_patches only if every grid point solves. Points within 3° of a joint
stop are reported: today that is pen_pitch near 0°, 0.7° above its stop, the
same margin the Nov 24 dry runs accepted.
The mock planner (Plan in the job window) still has the final word: it checks
collisions and whole strokes.

    tools/check_drawing_reach.py [--setup FILE] [--grid 5] [--out FILE]
"""
import argparse
import copy
import json
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from pinchy_bringup.control_contract import JOINTS
from pinchy_motion.drawing_surfaces import PATCHES, default_setup_path, read_setup, surface_point
from pinchy_motion.feasibility import axis_frame
from pinchy_motion.geometry import model_limits
from pinchy_motion.ik import BoundedIK

ROOT = Path(__file__).resolve().parents[1]
MIN_RESERVE_DEG = 3.


def solver():
    model = ET.parse(ROOT / 'src/pinchy_description/urdf/pinchy_arm.urdf').getroot()
    profile = json.loads((ROOT / 'calibration/arm.json').read_text())
    limits = model_limits(model)
    for name in JOINTS:
        limits[name].update(lower=profile['joints'][name]['min_radians'], upper=profile['joints'][name]['max_radians'])
    return BoundedIK(model, limits)


def check(setup, grid=5, budget=.8):
    ik = solver()
    rows = []
    for patch_id, patch in PATCHES.items():
        mounted = copy.deepcopy(setup)
        mounted['mounted'] = dict(object=patch['object'], seating_yaw_deg=0)
        width, height = patch['extent_mm']
        q = np.zeros(len(JOINTS))
        solved, reserves, misses, limiting, began = 0, [], [], {}, time.monotonic()
        # Serpentine order, so each search starts from its neighbour's answer as a stroke would.
        for row, v in enumerate(np.linspace(-height / 2, height / 2, grid)):
            for u in (np.linspace(-width / 2, width / 2, grid)[::1 if row % 2 == 0 else -1]):
                point, normal = surface_point(mounted, patch_id, u, v)
                target = axis_frame(point + normal * setup['drawing']['stand_off_m'], -normal)
                answer = ik.search(target, q, 'tool_axis', budget=budget, attempts=32)
                if answer is None:
                    misses.append([round(float(u), 1), round(float(v), 1)])
                    continue
                q = np.array(answer)
                solved += 1
                margins = np.degrees(np.minimum(q - ik.lower, ik.upper - q))
                reserves.append(float(margins.min()))
                if margins.min() < MIN_RESERVE_DEG:
                    name = JOINTS[int(np.argmin(margins))]
                    limiting[name] = limiting.get(name, 0) + 1
        total = grid * grid
        reachable = solved == total
        low_reserve = bool(reserves) and min(reserves) < MIN_RESERVE_DEG
        rows.append(dict(patch_id=patch_id, solved=solved, points=total, minimum_reserve_deg=round(min(reserves), 1) if reserves else None,
                         unsolved_uv_mm=misses, points_near_a_limit_by_joint=limiting, low_reserve=low_reserve, candidate=reachable, elapsed_s=round(time.monotonic() - began, 1)))
        print(f"{patch_id:22s} {solved:3d}/{total} solved, min joint reserve "
              f"{rows[-1]['minimum_reserve_deg'] if reserves else '-':>5}°  {'CANDIDATE' if reachable else 'not all reachable'}"
              + (f"  near limit: {limiting}" if limiting else ''), flush=True)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--setup', default=str(default_setup_path()))
    parser.add_argument('--grid', type=int, default=5)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    setup = read_setup(args.setup)
    rows = check(setup, args.grid)
    report = dict(physical_motors_moved=False, collision_checked=False, whole_strokes_checked=False,
                  finite_search_failure_is_not_impossibility=True, placement=setup['platform'],
                  stand_off_m=setup['drawing']['stand_off_m'], minimum_reserve_deg=MIN_RESERVE_DEG, results=rows)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(report, indent=2) + '\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
