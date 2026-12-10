"""Turn a validated drawing_job v1 into ordinary local job parts.

No ROS, planning or execution. Each part is a normal job file
(job_files.normalize) using the established pattern from the example jobs:
a stroke step that plans its own pen-up approach, then a straight lift along
the surface normal. Parts are planned, previewed and executed by the operator
through the existing job window like any other job.

Air mode (default) traces each stroke a few millimetres off the surface with
no contact labels. Contact mode labels the trace as contact; the motion server
rejects contact on hardware until physical contact is qualified. Pressure mode
(December 9) plans each stroke at the stand-off with automatic pressure: the
controller seeks along the face normal until the pen touches, holds 1 s, then
draws while correcting along that normal. Flat faces only; every stroke has its
own pen-up approach.
"""
import math
from collections import Counter

import numpy as np

from . import job_files
from .drawing_surfaces import PATCHES, surface_point

MAX_PART_WAYPOINTS = 512
APPROACH_SECONDS = 2.          # pen-up approach allowance; planned approaches after a lift took 0.4-1.3 s (6 Dec mock)
APPROACH_SPEED_M_S = .02       # conservative TCP speed assumed for the approach distance
STEP_OVERHEAD_SECONDS = .5
MIN_ENFORCED_LENGTH_M = .004   # shorter traces use joint timing instead of a constant TCP speed
DOT_TRAVEL_M = .001
CORNER_DEG = 45.               # turns sharper than this stop the pen: a constant-speed curve can't take them


def _length(points):
    return float(sum(np.linalg.norm(np.subtract(b, a)) for a, b in zip(points, points[1:])))


def order_strokes(strokes):
    """Nearest-neighbour order from the first stroke. Strokes are never reversed."""
    remaining = list(range(1, len(strokes)))
    order = [0]
    while remaining:
        end = np.array(strokes[order[-1]][-1], dtype=float)
        best = min(remaining, key=lambda i: (float(np.linalg.norm(np.array(strokes[i][0], dtype=float) - end)), i))
        order.append(best)
        remaining.remove(best)
    return order


def pressure_surface(setup, patch_id):
    """The face a pressure stroke touches: outward normal, normal offset and scene object."""
    if PATCHES[patch_id]['surface']['kind'] != 'plane':
        raise ValueError(f'Pressure drawing needs a flat face; {patch_id} is curved (use air mode)')
    point, normal = surface_point(setup, patch_id, 0., 0.)
    return dict(object_id='drawing_object_' + setup['mounted']['object'], name=PATCHES[patch_id]['object_name'] + ' ' + PATCHES[patch_id]['face_name'].lower(),
                normal=[float(c) for c in normal], offset_m=float(normal @ point))


def _point_set(name, waypoints, drawing, *, approach, speed, acceleration, enforce, surface=None, drag_tilt_deg=0., pressure_hold='band',
               press_m=None):
    extra = dict(pressure_mode='regulate', pressure_surface=surface) if surface else {}
    if surface and pressure_hold != 'band':
        extra['pressure_hold'] = pressure_hold  # 'touch': keep the touch-down depth, no pressure band
    if surface and press_m is not None:
        extra['pressure_press_m'] = float(press_m)  # past the touch (band/touch) or past the face (fixed)
    if drag_tilt_deg and approach:
        extra['drag_tilt_deg'] = float(drag_tilt_deg)  # pen leans back against the stroke direction
    return dict(**extra, schema_version=1, name=name, frame='base_link', tcp_frame='pointer_tip',
        units={'position': 'm', 'orientation': 'deg'}, orientation_mode='tool_axis',
        style='spline' if len(waypoints) >= 3 else 'polyline', allow_contact_ramps=False,
        plan_pen_up_approach=approach, enforce_tcp_speed=enforce,
        joint_speed_deg_s=drawing['joint_speed_deg_s'], joint_acceleration_deg_s2=drawing['joint_acceleration_deg_s2'],
        tcp_speed_m_s=speed, tcp_acceleration_m_s2=acceleration, tcp_min_speed_m_s=0., waypoints=waypoints)


def pen_direction(point, normal, drawing):
    """Pen axis into the face: square to it, or leaned a fixed pen_lean_deg with the barrel toward the arm.

    The lean is the same all along a stroke (no rotation while drawing), so it does not depend on
    the stroke direction. The barrel tips toward base_link's z axis, the way the arm reaches.
    """
    lean = math.radians(drawing.get('pen_lean_deg', 0.))
    normal = np.asarray(normal, float)
    if not lean:
        return -normal
    toward = -np.array([point[0], point[1], 0.])
    toward -= normal * (toward @ normal)
    if np.linalg.norm(toward) < 1e-6:
        return -normal
    barrel = math.cos(lean) * normal + math.sin(lean) * toward / np.linalg.norm(toward)
    return -barrel / np.linalg.norm(barrel)


def fit_to_face(strokes, extent_mm, fill):
    """Scale the drawing evenly and centre it so it fills `fill` of the face (0 = leave as drawn).

    Never shrinks a drawing that already fills more than that; keeps its proportions."""
    if not fill:
        return strokes
    points = np.array([p for s in strokes for p in s], float)
    low, high = points.min(axis=0), points.max(axis=0)
    size = np.maximum(high - low, 1e-6)
    scale = max(1., min(fill * extent_mm[0] / size[0], fill * extent_mm[1] / size[1]))
    centre = (low + high) / 2
    return [[[float(c) for c in (np.asarray(p, float) - centre) * scale] for p in s] for s in strokes]


def _stroke_geometry(setup, patch_id, stroke):
    """base_link trace points, pen directions (into the surface) and the last outward normal."""
    drawing = setup['drawing']
    contact = drawing['mode'] == 'contact'
    if len(stroke) == 1:
        point, normal = surface_point(setup, patch_id, *stroke[0])
        offsets = [drawing['stand_off_m'] + DOT_TRAVEL_M, drawing['stand_off_m']]
        points = [point + normal * offset for offset in offsets]
        normals = [normal, normal]
        labels = [False, contact]
    else:
        points, normals, labels = [], [], []
        for index, (u, v) in enumerate(stroke):
            point, normal = surface_point(setup, patch_id, u, v)
            points.append(point + normal * drawing['stand_off_m'])
            normals.append(normal)
            labels.append(contact and index > 0)
    waypoints = [dict(xyz=[float(c) for c in p], direction=[float(c) for c in pen_direction(p, n, drawing)], contact=c)
                 for p, n, c in zip(points, normals, labels)]
    return waypoints, points, normals[-1]


def _chunks(stroke, drawing, budget_s):
    """Split a stroke so each piece fits one part's time budget; pieces share endpoints."""
    if len(stroke) < 3:
        return [stroke]
    limit = max(.005, (budget_s - 2 * (APPROACH_SECONDS + STEP_OVERHEAD_SECONDS) - 5.) * drawing['stroke_speed_m_s'])
    pieces, current, length = [], [stroke[0]], 0.
    for previous, point in zip(stroke, stroke[1:]):
        step = math.dist(previous, point) / 1000.
        if length + step > limit and len(current) >= 2:
            pieces.append(current)
            current, length = [previous], 0.
        current.append(point)
        length += step
    pieces.append(current)
    return pieces


def _corners(stroke):
    """Split a stroke where it turns more than CORNER_DEG; the pieces share the corner point."""
    pieces, current = [], [stroke[0]]
    for before, corner, after in zip(stroke, stroke[1:], stroke[2:]):
        current.append(corner)
        a, b = np.subtract(corner, before), np.subtract(after, corner)
        if np.dot(a, b) < math.cos(math.radians(CORNER_DEG)) * np.linalg.norm(a) * np.linalg.norm(b):
            pieces.append(current)
            current = [corner]
    if len(stroke) > 1:
        current.append(stroke[-1])
    return pieces + [current]


def convert(job, setup, drag_tilt_deg=0., pressure_hold='band', press_m=None, start_stroke=1):
    """Return {'parts': [normalized job dicts], 'summary': {...}} for a validated drawing job.

    start_stroke (1-based, as in the 'Stroke N' step names): draw that stroke and every stroke the
    full drawing would draw after it, in the same order; earlier strokes are left out (resume)."""
    target = job['target']
    patch_id = target['patch_id']
    if patch_id not in PATCHES or PATCHES[patch_id]['object'] != target['object'] or PATCHES[patch_id]['face'] != target['face']:
        raise ValueError('Unknown or inconsistent target patch')
    if patch_id not in setup['enabled_patches']:
        raise ValueError(f'Patch {patch_id} is not enabled in the drawing setup')
    if list(job['extent_mm']) != list(PATCHES[patch_id]['extent_mm']):
        # Drawings made for an earlier, smaller extent of the same face still fit when every
        # point lies inside the current face (coordinates are centred). New website jobs are
        # still checked for an exact match by the bridge.
        width, height = PATCHES[patch_id]['extent_mm']
        if any(abs(u) > width / 2 or abs(v) > height / 2 for stroke in job['strokes'] for u, v in stroke):
            raise ValueError(f"Job was drawn for a {job['extent_mm'][0]}x{job['extent_mm'][1]} mm face and does not fit the current {width}x{height} mm face")
    drawing = setup['drawing']
    pressure = drawing['mode'] == 'pressure'
    surface = pressure_surface(setup, patch_id) if pressure else None
    strokes = fit_to_face(job['strokes'], PATCHES[patch_id]['extent_mm'], drawing.get('fill_face', 0.))
    if pressure:
        # A pressure stroke needs travel along the face: a single dot becomes a 1 mm dash.
        width = PATCHES[patch_id]['extent_mm'][0] / 2
        strokes = [s if len(s) > 1 else [s[0], [s[0][0] + (1. if s[0][0] + 1. <= width else -1.), s[0][1]]] for s in strokes]
    budget = drawing['max_part_seconds']
    max_steps = drawing['max_part_steps'] - drawing['max_part_steps'] % 2
    order = order_strokes(strokes)
    if start_stroke != 1:
        if not 1 <= start_stroke <= len(strokes) or int(start_stroke) != start_stroke:
            raise ValueError(f'Start stroke must be 1 to {len(strokes)}')
        order = order[order.index(int(start_stroke) - 1):]
    # (stroke index, points, joined): a joined piece goes on from the previous piece's
    # corner without lifting; the pen stops there, then sets off in the new direction.
    pieces = [(index, corner_piece, n > 0 and not pressure) for index in order for chunk in _chunks(strokes[index], drawing, budget)
              for n, corner_piece in enumerate(_corners(chunk))]
    pieces_per_stroke = Counter(index for index, _, _ in pieces)

    parts, estimates, current, seconds, waypoints = [], [], [], 0., 0
    previous_end, pending_lift = None, None  # the last piece's lift, dropped if the next piece is joined
    for number, (index, piece, joined) in enumerate(pieces, start=1):
        trace, points, normal = _stroke_geometry(setup, patch_id, piece)
        lift_end = points[-1] + normal * drawing['lift_m']
        length = _length(points)
        enforce = length >= MIN_ENFORCED_LENGTH_M
        approach_s = 0. if joined else APPROACH_SECONDS + (np.linalg.norm(points[0] - previous_end) / APPROACH_SPEED_M_S if previous_end is not None else 6.)
        stroke_s = length / drawing['stroke_speed_m_s'] + drawing['stroke_speed_m_s'] / drawing['stroke_acceleration_m_s2'] + STEP_OVERHEAD_SECONDS
        lift_s = drawing['lift_m'] / drawing['lift_speed_m_s'] + drawing['lift_speed_m_s'] / .02 + STEP_OVERHEAD_SECONDS
        pair_s = approach_s + stroke_s + lift_s
        pair_points = len(trace) + 2
        if current and (len(current) + 3 > max_steps or seconds + pair_s > budget or waypoints + pair_points > MAX_PART_WAYPOINTS):
            current.append(pending_lift[0])  # a part always ends lifted
            parts.append(current)
            estimates.append(seconds)
            current, seconds, waypoints = [], 0., 0
            joined, approach_s = False, APPROACH_SECONDS + 6.
            pair_s = approach_s + stroke_s + lift_s
        elif pending_lift and not joined:
            current.append(pending_lift[0])
        elif pending_lift:  # joined: no lift, so take back its time and waypoints
            seconds -= pending_lift[1]
            waypoints -= 2
        label = f'Stroke {index + 1}' + (f' piece {number}' if pieces_per_stroke[index] > 1 else '')
        stroke_step = dict(step_id=f's{number:03d}', name=label, kind='stroke',
            point_set=_point_set(label, trace, drawing, approach=not joined, speed=drawing['stroke_speed_m_s'],
                                 acceleration=drawing['stroke_acceleration_m_s2'], enforce=enforce, surface=surface,
                                 drag_tilt_deg=drag_tilt_deg, pressure_hold=pressure_hold, press_m=press_m))
        if pressure:
            stroke_step['pressure'] = 'regulate'
            approach_s += 8.  # touch-down seek and 1 s hold, then unload
        tip_axis = [float(c) for c in pen_direction(points[-1], normal, drawing)]
        lift = [dict(xyz=[float(c) for c in points[-1]], direction=tip_axis, contact=False),
                dict(xyz=[float(c) for c in lift_end], direction=tip_axis, contact=False)]
        if drag_tilt_deg and not joined:
            # The stroke ends tilted: a first lift point at the same place but square to the face
            # would be a rotate-in-place step (rejected). Straighten the pen while lifting instead.
            lift = lift[1:]
        lift_step = dict(step_id=f'l{number:03d}', name=f'Lift {drawing["lift_m"] * 1000:g} mm after {label.lower()}', kind='pen_up',
            point_set=_point_set(f'Lift after {label.lower()}', lift, drawing, approach=False, speed=drawing['lift_speed_m_s'],
                                 acceleration=.02, enforce=True))
        current.append(stroke_step)
        pending_lift = (lift_step, lift_s)
        seconds += pair_s
        waypoints += pair_points
        previous_end = lift_end
    if current:
        current.append(pending_lift[0])
        parts.append(current)
        estimates.append(seconds)

    total = len(parts)
    placement = setup['platform']
    notes = (f"From drawing job {job['job_id']} (sha256 {job['content_sha256'][:16]}) on {patch_id}. "
             f"Mode: {drawing['mode']}, stand-off {drawing['stand_off_m'] * 1000:g} mm. "
             f"Object placement {'measured' if placement['verified'] else 'NOT measured: ' + placement['source']}. "
             'Plan, check the RViz preview, then Execute.')
    result = []
    for number, steps in enumerate(parts, start=1):
        result.append(job_files.normalize(dict(schema_version=2, job_id=f"{job['job_id']}.p{number}of{total}",
                                               name=f"{job['title']} ({number}/{total})", settings={}, steps=steps, notes=notes)))
    summary = dict(drawing_job_id=job['job_id'], patch_id=patch_id, mode=drawing['mode'], stroke_order=[i + 1 for i in order],
                   pieces=len(pieces), parts=total, estimated_seconds=[round(s, 1) for s in estimates],
                   placement_verified=placement['verified'])
    return dict(parts=result, summary=summary)
