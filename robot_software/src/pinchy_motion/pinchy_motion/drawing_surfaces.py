"""Drawable surface patches on the Dec 2 objects, and where they are.

Pure geometry: no ROS, planning or motor access. Maps a drawing job's patch
coordinates (u, v in mm, origin at the patch centre, u right and v up as seen
looking at the face) to base_link points and outward surface normals.

Object frame (config/fixtures_2026_12_02.json): origin at the bottom centre of
the object's body on the platform top, +X away from the robot, +Y to the robot's
left, +Z up, seating yaw 0. Dimensions are the Dec 2 CAD, checked against the
Object_*.stl meshes; see interfaces/drawing_job/README.md. These are NOT the
nominal dry-run shapes in nominal_paths.py (40 mm cylinder, R100 pipe).
"""
import copy
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

SQRT_HALF = math.sqrt(.5)
CYLINDER_RADIUS_MM = 35.
MUG_RADIUS_MM = 60.  # Dec 8 big mug: straight 120 mm wall, 150 tall, open top, handle at the back (+X)
PIPE_RADIUS_MM = 60.
PIPE_AXIS_XZ_MM = (-32.5, 63.)
PIPE_CENTRE_ANGLE = math.radians(45.)
MAX_TILT_DEG = 10.


def _plane(centre, u_axis, v_axis, normal):
    centre, u_axis, v_axis, normal = (np.array(v, dtype=float) for v in (centre, u_axis, v_axis, normal))
    def point(u, v):
        return centre + u * u_axis + v * v_axis, normal
    return point


def _upright_cylinder(radius_mm, centre_z_mm):
    def point(u, v):
        angle = u / radius_mm  # positive u wraps toward -Y: right, seen from the robot
        normal = np.array([-math.cos(angle), -math.sin(angle), 0.])
        return np.array([0., 0., centre_z_mm + v]) + radius_mm * normal, normal
    return point


_cylinder_side = _upright_cylinder(CYLINDER_RADIUS_MM, 40.)


def _pipe_curve(u, v):
    angle = PIPE_CENTRE_ANGLE + v / PIPE_RADIUS_MM  # positive v climbs the curve
    ax, az = PIPE_AXIS_XZ_MM
    point = np.array([ax + PIPE_RADIUS_MM * math.sin(angle), -u, az - PIPE_RADIUS_MM * math.cos(angle)])
    return point, np.array([-math.sin(angle), 0., math.cos(angle)])  # concave: outward points at the axis


# patch_id: object, names, extent (mm), catalog display shape, and the mapper.
# Front-face extents (Dec 8): the face minus 2 mm wherever a sharp edge bounds it, so the website's
# movable, perspective-warped paper (website/public/anamorphic.js) can sit anywhere it allows.
# The cylinder side is 70 mm around (about +/-57 deg) by 76 mm tall: on Dec 10 the pen reached
# +/-59 deg but not 62 deg to the robot's right (tools/check_drawing_reach.py, IK only, saved placement).
# The mug side reached all of its 110 mm (+/-52 deg) but not +/-57 deg.
PATCHES = {
    'plane_45_deg.slope': dict(object='plane_45_deg', object_name='45° plane', face='slope', face_name='Sloped face',
        extent_mm=[66, 80], surface={'kind': 'plane'}, uv_description='u to the right, v up the slope, seen from the robot side',
        map=_plane((0, 0, 33), (0, -1, 0), (SQRT_HALF, 0, SQRT_HALF), (-SQRT_HALF, 0, SQRT_HALF))),
    'cube.front': dict(object='cube', object_name='Cube', face='front', face_name='Front face',
        extent_mm=[56, 56], surface={'kind': 'plane'}, uv_description='u to the right, v up, seen from the robot side',
        map=_plane((-30, 0, 30), (0, -1, 0), (0, 0, 1), (-1, 0, 0))),
    'cube.top': dict(object='cube', object_name='Cube', face='top', face_name='Top face',
        extent_mm=[50, 50], surface={'kind': 'plane'}, uv_description='u to the right, v away from the robot, seen from above',
        map=_plane((0, 0, 60), (0, -1, 0), (1, 0, 0), (0, 0, 1))),
    'cylinder.side': dict(object='cylinder', object_name='Cylinder', face='side', face_name='Side (wraps around)',
        extent_mm=[70, 76], surface={'kind': 'cylinder_convex', 'radius_mm': CYLINDER_RADIUS_MM, 'wrap_axis': 'u'},
        uv_description='u around the side to the right, v up, seen from the robot side', map=_cylinder_side),
    'cylinder.top': dict(object='cylinder', object_name='Cylinder', face='top', face_name='Top face',
        extent_mm=[45, 45], surface={'kind': 'plane'}, uv_description='u to the right, v away from the robot, seen from above',
        map=_plane((0, 0, 80), (0, -1, 0), (1, 0, 0), (0, 0, 1))),
    'quarter_pipe.curve': dict(object='quarter_pipe', object_name='Quarter pipe', face='curve', face_name='Curved face',
        extent_mm=[66, 90], surface={'kind': 'cylinder_concave', 'radius_mm': PIPE_RADIUS_MM, 'wrap_axis': 'v'},
        uv_description='u to the right, v up the curve, seen from the robot side', map=_pipe_curve),
    # The mug's front: 110 mm around (about +/-52 deg, clear of the handle at the back) by 140 mm (z 5..145).
    'mug.side': dict(object='mug', object_name='Big mug', face='side', face_name='Side (wraps around)',
        extent_mm=[110, 140], surface={'kind': 'cylinder_convex', 'radius_mm': MUG_RADIUS_MM, 'wrap_axis': 'u'},
        uv_description='u around the side to the right, v up, seen from the robot side', map=_upright_cylinder(MUG_RADIUS_MM, 75.)),
}
OBJECT_MESHES = {
    'platform': 'package://pinchy_description/meshes/2026_12_02/Platform_v3.stl',
    'cube': 'package://pinchy_description/meshes/2026_12_02/Object_Cube.stl',
    'cylinder': 'package://pinchy_description/meshes/2026_12_02/Object_Cylinder.stl',
    'plane_45_deg': 'package://pinchy_description/meshes/2026_12_02/Object_45Deg_Plane.stl',
    'quarter_pipe': 'package://pinchy_description/meshes/2026_12_02/Object_Quarter_Pipe.stl',
    'mug': 'package://pinchy_description/meshes/2026_12_08_objects/Object_Mug.stl',
}
PLATFORM_HEIGHT_M = .035
DRAWING_DEFAULTS = dict(mode='air', stand_off_m=.005, lift_m=.010, stroke_speed_m_s=.006, stroke_acceleration_m_s2=.02,
    lift_speed_m_s=.006, joint_speed_deg_s=60., joint_acceleration_deg_s2=180., max_part_seconds=90., max_part_steps=64, pen_lean_deg=0., fill_face=0.)


def patch_point(patch_id, u_mm, v_mm):
    """Object-frame point (m) and unit outward normal for patch coordinates (mm)."""
    patch = PATCHES[patch_id]
    width, height = patch['extent_mm']
    if abs(u_mm) > width / 2 + 1e-9 or abs(v_mm) > height / 2 + 1e-9:
        raise ValueError(f'Point ({u_mm}, {v_mm}) mm is outside patch {patch_id}')
    point, normal = patch['map'](float(u_mm), float(v_mm))
    return point / 1000., normal / np.linalg.norm(normal)


def _number(value, label, low=None, high=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(label + ' must be a finite number')
    if (low is not None and value < low) or (high is not None and value > high):
        raise ValueError(label + ' is outside its allowed range')
    return float(value)


def normalize_setup(data):
    """Validate the operator's drawing setup; never fills in an unverified placement silently."""
    if not isinstance(data, dict) or data.get('schema_version') != 1:
        raise ValueError('Drawing setup needs schema_version 1')
    allowed = {'schema_version', 'robot_id', 'platform', 'mounted', 'enabled_patches', 'drawing', 'notes'}
    if set(data) - allowed:
        raise ValueError('Unknown drawing setup fields: ' + ', '.join(sorted(set(data) - allowed)))
    robot_id = data.get('robot_id')
    if not isinstance(robot_id, str) or not robot_id or len(robot_id) > 64 or not all(c.isalnum() or c in '_-' for c in robot_id):
        raise ValueError('robot_id needs 1..64 letters, digits, _ or -')
    platform = data.get('platform')
    if not isinstance(platform, dict) or set(platform) - {'top_center_m', 'yaw_deg', 'verified', 'source', 'tilt_deg'}:
        raise ValueError('platform needs top_center_m, yaw_deg, verified and source (and optionally tilt_deg)')
    centre = platform.get('top_center_m')
    if not isinstance(centre, list) or len(centre) != 3:
        raise ValueError('platform.top_center_m needs three values')
    centre = [_number(v, 'platform.top_center_m', -1., 1.) for v in centre]
    yaw = _number(platform.get('yaw_deg'), 'platform.yaw_deg', -180., 180.)
    if not isinstance(platform.get('verified'), bool) or not isinstance(platform.get('source'), str):
        raise ValueError('platform.verified must be true/false and platform.source must say where the pose came from')
    tilt = platform.get('tilt_deg')
    if tilt is not None:
        if not isinstance(tilt, list) or len(tilt) != 3:
            raise ValueError('platform.tilt_deg needs three values (a rotation vector in degrees)')
        tilt = [_number(v, 'platform.tilt_deg', -MAX_TILT_DEG, MAX_TILT_DEG) for v in tilt]
        if math.hypot(*tilt) > MAX_TILT_DEG:
            raise ValueError(f'platform.tilt_deg is limited to {MAX_TILT_DEG:g} degrees')
    mounted = data.get('mounted')
    objects = {p['object'] for p in PATCHES.values()}
    if not isinstance(mounted, dict) or set(mounted) != {'object', 'seating_yaw_deg'} or mounted['object'] not in objects:
        raise ValueError('mounted needs object (one of ' + ', '.join(sorted(objects)) + ') and seating_yaw_deg')
    if mounted['seating_yaw_deg'] not in (0, 90, 180, 270):
        raise ValueError('seating_yaw_deg must be 0, 90, 180 or 270')
    enabled = data.get('enabled_patches')
    if not isinstance(enabled, list) or len(set(enabled)) != len(enabled) or any(p not in PATCHES for p in enabled):
        raise ValueError('enabled_patches must list known patch IDs once each')
    if any(PATCHES[p]['object'] != mounted['object'] for p in enabled):
        raise ValueError('Only patches of the mounted object can be enabled')
    drawing = dict(DRAWING_DEFAULTS)
    given = data.get('drawing', {})
    if not isinstance(given, dict) or set(given) - set(DRAWING_DEFAULTS):
        raise ValueError('Unknown drawing settings')
    drawing.update(given)
    if drawing['mode'] not in ('air', 'contact', 'pressure'):
        raise ValueError('drawing.mode must be air, contact or pressure')
    limits = dict(stand_off_m=(0., .02), lift_m=(.003, .05), stroke_speed_m_s=(.001, .05), stroke_acceleration_m_s2=(.001, .5),
        lift_speed_m_s=(.001, .05), joint_speed_deg_s=(.1, 120.), joint_acceleration_deg_s2=(.1, 720.),
        max_part_seconds=(10., 120.), max_part_steps=(2, 64), pen_lean_deg=(0., 10.), fill_face=(0., .95))
    for key, (low, high) in limits.items():
        drawing[key] = _number(drawing[key], 'drawing.' + key, low, high)
    drawing['max_part_steps'] = int(drawing['max_part_steps'])
    if drawing['mode'] in ('air', 'pressure') and drawing['stand_off_m'] < .002:
        raise ValueError(drawing['mode'].capitalize() + ' drawing needs a stand-off of at least 2 mm')
    if drawing['mode'] == 'contact' and drawing['stand_off_m'] != 0:
        raise ValueError('Contact drawing uses a zero stand-off')
    result = dict(schema_version=1, robot_id=robot_id,
        platform=dict(top_center_m=centre, yaw_deg=yaw, verified=platform['verified'], source=platform['source']),
        mounted=dict(object=mounted['object'], seating_yaw_deg=mounted['seating_yaw_deg']), enabled_patches=list(enabled), drawing=drawing)
    if tilt is not None and math.hypot(*tilt) > 0:
        result['platform']['tilt_deg'] = tilt
    if 'notes' in data:
        result['notes'] = str(data['notes'])
    return result


def read_setup(path):
    return normalize_setup(json.loads(Path(path).read_text()))


def platform_pose(setup):
    """base_link <- platform top frame.

    Optional ``tilt_deg`` (December 9) is a small rotation vector in degrees, in the platform's own
    (yawed) frame, about the platform top centre. Only a pen touch-off fitted with tilt=True writes
    it (not the default: the owner keeps the modelled face angle and centres it on the touched
    corners). The camera never sets it (tracking assumes level)."""
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler('z', setup['platform']['yaw_deg'], degrees=True).as_matrix()
    if setup['platform'].get('tilt_deg'):
        matrix[:3, :3] = matrix[:3, :3] @ Rotation.from_rotvec(setup['platform']['tilt_deg'], degrees=True).as_matrix()
    matrix[:3, 3] = setup['platform']['top_center_m']
    return matrix


def object_pose(setup):
    """base_link <- mounted object frame (platform top, turned by the seating yaw)."""
    seat = np.eye(4)
    seat[:3, :3] = Rotation.from_euler('z', setup['mounted']['seating_yaw_deg'], degrees=True).as_matrix()
    return platform_pose(setup) @ seat


def surface_point(setup, patch_id, u_mm, v_mm):
    """base_link point (m) and outward unit normal for the mounted object's patch."""
    if PATCHES[patch_id]['object'] != setup['mounted']['object']:
        raise ValueError(f'Patch {patch_id} is not on the mounted object ({setup["mounted"]["object"]})')
    point, normal = patch_point(patch_id, u_mm, v_mm)
    pose = object_pose(setup)
    return pose[:3, :3] @ point + pose[:3, 3], pose[:3, :3] @ normal


def catalog(setup):
    """surface_catalog v1 for the server.

    Every face is offered, whatever is mounted now: visitors can send a drawing for any object, and the
    operator mounts that object when drawing it (the draw window switches the setup to it). The version
    covers only the faces themselves, so moving the platform or changing the mounted object does not turn
    away drawings already sent for the previous version. Reach is checked when a part is planned."""
    patches = []
    for patch_id, patch in PATCHES.items():
        entry = {k: copy.deepcopy(patch[k]) for k in ('object', 'object_name', 'face', 'face_name', 'extent_mm', 'surface', 'uv_description')}
        entry.update(patch_id=patch_id, enabled=True,
            contact_qualified=False)  # Physical contact is not qualified; every patch is air drawing for now.
        patches.append(entry)
    body = dict(format='pinchy.surface_catalog', version=1, robot_id=setup['robot_id'], patches=patches)
    digest = hashlib.sha256(json.dumps(body, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
    return dict(body, catalog_version='s-' + digest[:16])


def scene_definition(setup):
    """Planning-scene YAML content: platform and mounted object meshes at the setup pose."""
    platform = platform_pose(setup)
    mesh_base = platform.copy()
    mesh_base[:3, 3] -= platform[:3, :3] @ [0., 0., PLATFORM_HEIGHT_M]  # the platform mesh origin is on the table
    objects = [dict(id='example_floor', frame='base_link', size=[1.2, 1.2, .04], center=[0., 0., -.04])]
    for identity, pose, mesh in (('drawing_platform', mesh_base, OBJECT_MESHES['platform']),
                                 ('drawing_object_' + setup['mounted']['object'], object_pose(setup), OBJECT_MESHES[setup['mounted']['object']])):
        objects.append(dict(id=identity, frame='base_link', type='mesh', resource=mesh, scale=[.001, .001, .001],
            center=[float(v) for v in pose[:3, 3]], rpy_deg=[float(v) for v in Rotation.from_matrix(pose[:3, :3]).as_euler('xyz', degrees=True)]))
    verified = 'measured' if setup['platform']['verified'] else 'NOT measured: ' + setup['platform']['source']
    return dict(description=f"Drawing platform with {setup['mounted']['object']} (seating yaw {setup['mounted']['seating_yaw_deg']}°); placement {verified}",
        objects=objects)


def default_setup_path():
    """calibration/drawing_setup.json next to arm.json; PINCHY_DRAWING_SETUP overrides."""
    import os
    if os.environ.get('PINCHY_DRAWING_SETUP'):
        return Path(os.environ['PINCHY_DRAWING_SETUP']).expanduser()
    for parent in Path(__file__).resolve().parents:
        if (parent / 'calibration/arm.json').exists():
            return parent / 'calibration/drawing_setup.json'
    return Path.home() / '.config/pinchy/drawing_setup.json'
