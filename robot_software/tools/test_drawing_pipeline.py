#!/usr/bin/python3
"""Drawing pipeline on the Jetson: mapper, converter, validator, inbox, bridge.

No ROS processes, planning or motors. Planning the converted parts is the
mock end-to-end check in docs/drawing_pipeline.md.
"""
import copy
import http.server
import json
import math
import os
import socketserver
import struct
import tempfile
import threading
import time
import unittest
from unittest import mock
from pathlib import Path

import numpy as np

from pinchy_motion import job_files
from pinchy_motion.drawing_jobs import convert, order_strokes
from pinchy_motion.drawing_surfaces import (PATCHES, catalog, normalize_setup, patch_point, read_setup,
                                            scene_definition, surface_point)
from pinchy_motion.scene_geometry import collision_object, scene_objects
from pinchy_web_bridge import validate
from pinchy_web_bridge.bridge import Bridge, read_token
from pinchy_web_bridge.client import Client, Refused, Transient, check_base
from pinchy_web_bridge.inbox import Inbox, clean_detail

ROOT = Path(__file__).resolve().parents[1]
INTERFACES = ROOT.parent / 'interfaces/drawing_job'
MESHES = ROOT / 'src/pinchy_description/meshes/2026_12_02'
MESH_FILES = {'plane_45_deg': 'Object_45Deg_Plane.stl', 'cube': 'Object_Cube.stl',
              'cylinder': 'Object_Cylinder.stl', 'quarter_pipe': 'Object_Quarter_Pipe.stl',
              'mug': '../2026_12_08_objects/Object_Mug.stl'}


# The live calibration file changes whenever the platform is captured, followed or touched
# off; these tests use the Dec 2 design placement instead.
DESIGN_PLATFORM = {"top_center_m": [0.2788353, 0.0, 0.029456], "yaw_deg": 0.0, "verified": False,
                   "source": "Dec 2 design placement (test fixture)"}


def design_setup_data():
    data = json.loads((ROOT / 'calibration/drawing_setup.json').read_text())
    data['platform'] = copy.deepcopy(DESIGN_PLATFORM)
    data['drawing'] = dict(mode='air', stand_off_m=.005)
    return data


def setup_for(obj='plane_45_deg', patches=('plane_45_deg.slope',), **drawing):
    data = design_setup_data()
    data['mounted'] = dict(object=obj, seating_yaw_deg=0)
    data['enabled_patches'] = list(patches)
    data['drawing'].update(drawing)
    return normalize_setup(data)


def example_job(setup=None, **changes):
    job = json.loads((INTERFACES / 'examples/drawing_job.example.json').read_text())
    if setup is not None:
        job['target']['catalog_version'] = catalog(setup)['catalog_version']
    job.update(changes)
    if 'strokes' in changes:
        stats = validate.stats(job['strokes'])
        job['stats'] = dict(stats, draw_length_mm=round(stats['draw_length_mm'], 1), travel_length_mm=round(stats['travel_length_mm'], 1))
    job['content_sha256'] = validate.content_hash(job)
    return job


def triangles(name):
    data = (MESHES / name).read_bytes()
    count = struct.unpack_from('<I', data, 80)[0]
    return np.frombuffer(data, offset=84, count=count, dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))['v'].astype(float)


def ray_distance(origin, direction, tris):
    e1, e2 = tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    p = np.cross(direction, e2)
    det = (e1 * p).sum(1)
    ok = np.abs(det) > 1e-12
    inverse = np.where(ok, 1 / np.where(ok, det, 1), 0)
    s = origin - tris[:, 0]
    u = (s * p).sum(1) * inverse
    q = np.cross(s, e1)
    v = (q * direction).sum(1) * inverse
    t = (e2 * q).sum(1) * inverse
    hit = ok & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (t > 1e-9)
    if not hit.any():
        return None, None
    i = np.argmin(np.where(hit, t, np.inf))
    normal = np.cross(e1[i], e2[i])
    return t[i], normal / np.linalg.norm(normal)


class Surfaces(unittest.TestCase):
    def test_every_patch_lies_on_its_object_mesh(self):
        for patch_id, patch in PATCHES.items():
            tris = triangles(MESH_FILES[patch['object']])
            width, height = patch['extent_mm']
            for u in np.linspace(-width / 2, width / 2, 5):
                for v in np.linspace(-height / 2, height / 2, 5):
                    point, normal = patch_point(patch_id, u, v)
                    distance, face = ray_distance(point * 1000 + normal, -normal, tris)
                    with self.subTest(patch=patch_id, u=u, v=v):
                        self.assertIsNotNone(distance)
                        self.assertAlmostEqual(distance, 1., delta=.02)  # faceted curves: < 0.01 mm
                        self.assertLess(math.degrees(math.acos(min(1., abs(face @ normal)))), 1.5)

    def test_uv_axes_match_the_documented_frame(self):
        for patch_id, patch in PATCHES.items():
            centre, normal = patch_point(patch_id, 0, 0)
            right = patch_point(patch_id, 1, 0)[0] - centre
            up = patch_point(patch_id, 0, 1)[0] - centre
            with self.subTest(patch=patch_id):
                self.assertLess(right[1], 0)  # u is to the robot's right (-Y)
                self.assertGreater(up[2] + up[0], 0)  # v goes up or away
                self.assertAlmostEqual(np.linalg.norm(right) * 1000, 1., delta=1e-3)  # arc length on curves
                self.assertAlmostEqual(np.linalg.norm(up) * 1000, 1., delta=1e-3)
                self.assertAlmostEqual(float(np.cross(right, up) @ normal) * 1e6, 1., delta=1e-3)  # right-handed, outward

    def test_points_outside_the_patch_are_refused(self):
        with self.assertRaisesRegex(ValueError, 'outside'):
            patch_point('plane_45_deg.slope', PATCHES['plane_45_deg.slope']['extent_mm'][0] / 2 + .01, 0)

    def test_setup_and_object_pose(self):
        setup = setup_for()
        point, normal = surface_point(setup, 'plane_45_deg.slope', 0, 0)
        np.testing.assert_allclose(point, [.2788353, 0, .029456 + .033], atol=1e-9)
        turned = copy.deepcopy(setup)
        turned['mounted']['seating_yaw_deg'] = 90
        point, normal = surface_point(turned, 'plane_45_deg.slope', 0, 0)
        np.testing.assert_allclose(normal, [0, -math.sqrt(.5), math.sqrt(.5)], atol=1e-9)
        with self.assertRaisesRegex(ValueError, 'not on the mounted'):
            surface_point(setup, 'cube.top', 0, 0)
        for bad in (dict(mounted=dict(object='cube', seating_yaw_deg=45)), dict(enabled_patches=['cube.top']),
                    dict(drawing=dict(stand_off_m=.001)), dict(drawing=dict(mode='contact')), dict(extra=1),
                    dict(platform=dict(top_center_m=[0, 0, float('nan')], yaw_deg=0, verified=False, source='x'))):
            data = design_setup_data()
            data.update(bad)
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                normalize_setup(data)

    def test_catalog_offers_every_face_and_keeps_its_version_when_the_setup_changes(self):
        setup = setup_for()
        first = catalog(setup)
        self.assertEqual(validate.schema_errors(first, 'surface_catalog.v1.schema.json'), [])
        self.assertEqual([p['patch_id'] for p in first['patches'] if p['enabled']], list(PATCHES))
        self.assertIn('mug.side', PATCHES)
        self.assertFalse(any(p['contact_qualified'] for p in first['patches']))
        moved = copy.deepcopy(setup)
        moved['platform']['top_center_m'][0] += .001
        moved['mounted']['object'], moved['enabled_patches'] = 'mug', ['mug.side']
        self.assertEqual(catalog(moved)['catalog_version'], first['catalog_version'])
        resized = copy.deepcopy(PATCHES['cube.front'])
        resized['extent_mm'] = [50, 50]
        with mock.patch.dict(PATCHES, {'cube.front': resized}):
            self.assertNotEqual(catalog(setup)['catalog_version'], first['catalog_version'])

    def test_scene_has_platform_and_object_meshes(self):
        objects = scene_objects(scene_definition(setup_for()))
        ids = [o.id for o in objects]
        self.assertEqual(ids, ['example_floor', 'drawing_platform', 'drawing_object_plane_45_deg'])
        self.assertAlmostEqual(objects[1].mesh_poses[0].position.z, .029456 - .035, places=9)
        self.assertEqual(len(objects[2].meshes[0].triangles), 10964)
        zs = [p.z for p in objects[2].meshes[0].vertices]
        self.assertAlmostEqual(max(zs), .063, places=6)
        for resource in ('package://pinchy_description/../x.stl', 'file:///etc/passwd', 'package://pinchy_description/meshes/missing.stl'):
            with self.subTest(resource=resource), self.assertRaises(ValueError):
                collision_object(dict(id='x', frame='base_link', center=[0, 0, 0], type='mesh', resource=resource))


class Converter(unittest.TestCase):
    def test_example_becomes_one_valid_air_part(self):
        setup = setup_for()
        result = convert(example_job(setup), setup)
        self.assertEqual(result['summary']['parts'], 1)
        part = result['parts'][0]
        self.assertEqual(job_files.normalize(copy.deepcopy(part)), part)
        self.assertEqual([s['kind'] for s in part['steps']], ['stroke', 'pen_up'] * 4)
        self.assertEqual(result['summary']['stroke_order'], [1, 3, 2, 4])
        for step in part['steps']:
            ps = step['point_set']
            self.assertFalse(any(w['contact'] for w in ps['waypoints']))
            self.assertEqual(ps['plan_pen_up_approach'], step['kind'] == 'stroke')
            self.assertEqual(ps['orientation_mode'], 'tool_axis')

    def test_trace_is_offset_along_the_normal_and_lifts_leave_the_surface(self):
        setup = setup_for()
        part = convert(example_job(setup), setup)['parts'][0]
        _, normal = surface_point(setup, 'plane_45_deg.slope', 0, 0)
        surface = surface_point(setup, 'plane_45_deg.slope', 0, 0)[0]
        for step in part['steps']:
            heights = [float((np.array(w['xyz']) - surface) @ normal) for w in step['point_set']['waypoints']]
            if step['kind'] == 'stroke':
                self.assertTrue(all(abs(h - .005) < 1e-9 or abs(h - .006) < 1e-9 for h in heights), heights)
            else:
                self.assertAlmostEqual(heights[0], .005, places=9)
                self.assertAlmostEqual(heights[1], .015, places=9)
            from scipy.spatial.transform import Rotation
            for w in step['point_set']['waypoints']:
                axis = Rotation.from_euler('xyz', w['rpy_deg'], degrees=True).as_matrix()[:, 2]
                np.testing.assert_allclose(axis, -normal, atol=1e-6)  # pen points into the surface

    def test_large_drawings_split_into_parts_within_every_limit(self):
        setup = setup_for()
        strokes = [[[round(-20 + i * .3, 3), -20.], [round(-20 + i * .3, 3), 20.]] for i in range(120)]
        result = convert(example_job(setup, strokes=strokes), setup)
        parts = result['parts']
        self.assertGreater(len(parts), 1)
        self.assertEqual(sum(len(p['steps']) for p in parts), 240)
        for part, seconds in zip(parts, result['summary']['estimated_seconds']):
            self.assertLessEqual(len(part['steps']), job_files.MAX_STEPS)
            self.assertLessEqual(sum(len(s['point_set']['waypoints']) for s in part['steps']), 512)
            self.assertLessEqual(seconds, setup['drawing']['max_part_seconds'])
            self.assertEqual(part['steps'][-1]['kind'], 'pen_up')
        self.assertEqual(len({p['job_id'] for p in parts}), len(parts))

    def test_long_strokes_are_cut_with_shared_endpoints(self):
        setup = setup_for(max_part_seconds=30.)
        stroke = [[round(-24 + i * .6, 3), round(20 * math.sin(i / 2), 3)] for i in range(80)]  # about 500 mm
        result = convert(example_job(setup, strokes=[stroke]), setup)
        traces = [s['point_set']['waypoints'] for p in result['parts'] for s in p['steps'] if s['kind'] == 'stroke']
        self.assertGreater(len(traces), 1)
        for a, b in zip(traces, traces[1:]):
            np.testing.assert_allclose(a[-1]['xyz'], b[0]['xyz'])

    SCRIBBLE = [[0.72, 4.2], [-1.96, 3.62], [-4.93, 1.85], [2.39, -0.29], [-0.25, -4.96], [5.42, -5.45],
                [6.61, -5.81], [6.65, -6.78], [7.68, -6.19]]  # a visitor's scribble that failed to plan, 7 Dec

    def test_sharp_corners_stop_the_pen_without_lifting_it(self):
        setup = setup_for()
        steps = convert(example_job(setup, strokes=[self.SCRIBBLE]), setup)['parts'][0]['steps']
        self.assertEqual([s['kind'] for s in steps], ['stroke'] * 6 + ['pen_up'])  # turns of 133, 103, 115, 71, 117°
        self.assertEqual([s['point_set']['plan_pen_up_approach'] for s in steps[:6]], [True] + [False] * 5)
        for a, b in zip(steps[:5], steps[1:6]):
            np.testing.assert_allclose(a['point_set']['waypoints'][-1]['xyz'], b['point_set']['waypoints'][0]['xyz'])
        drawn = [w['xyz'] for w in steps[0]['point_set']['waypoints']]
        drawn += [w['xyz'] for s in steps[1:6] for w in s['point_set']['waypoints'][1:]]
        self.assertEqual(len(drawn), len(self.SCRIBBLE))  # every point kept, none added

    def test_start_stroke_resumes_with_the_tail_of_the_full_drawing(self):
        setup = setup_for()
        strokes = [[[-20. + 5 * i, -10.], [-20. + 5 * i, 10.]] for i in range(6)]
        job = example_job(setup, strokes=strokes)
        names = lambda result: [s['name'] for p in result['parts'] for s in p['steps'] if s['kind'] == 'stroke']
        full = names(convert(job, setup))
        order = [int(name.split()[1]) for name in full]
        resumed = names(convert(job, setup, start_stroke=order[3]))
        self.assertEqual(resumed, full[3:])
        self.assertEqual(names(convert(job, setup, start_stroke=1)), full)
        with self.assertRaises(ValueError):
            convert(job, setup, start_stroke=len(strokes) + 1)

    def test_fill_face_scales_evenly_and_centres(self):
        from pinchy_motion.drawing_jobs import fit_to_face
        strokes = [[[10., 10.], [20., 10.]], [[10., 15.], [10., 20.]]]   # 10 x 10 mm, off centre
        fitted = np.array([p for s in fit_to_face(strokes, [66, 80], .8) for p in s])
        self.assertTrue(np.allclose(fitted.min(axis=0) + np.ptp(fitted, axis=0) / 2, 0.))
        self.assertTrue(np.allclose(np.ptp(fitted, axis=0), [52.8, 52.8]))   # width-limited, square kept
        self.assertEqual(fit_to_face(strokes, [66, 80], 0.), strokes)
        big = [[[-30., -38.], [30., 38.]]]
        self.assertTrue(np.allclose(fit_to_face(big, [66, 80], .8), big))    # never shrinks; already centred
        setup = setup_for(fill_face=.8)
        self.assertEqual(len(convert(example_job(setup, strokes=strokes), setup)['parts']), 1)

    def test_gentle_curves_stay_one_stroke(self):
        setup = setup_for()
        circle = [[round(15 * math.cos(a), 3), round(15 * math.sin(a), 3)] for a in np.linspace(0, 2 * math.pi, 40)]
        steps = convert(example_job(setup, strokes=[circle]), setup)['parts'][0]['steps']
        self.assertEqual([s['kind'] for s in steps], ['stroke', 'pen_up'])

    def test_a_part_never_ends_in_a_corner(self):
        setup = setup_for(max_part_steps=8)
        zigzag = [[-20. + 2 * i, 3. * (i % 2)] for i in range(20)]  # 18 corners
        parts = convert(example_job(setup, strokes=[zigzag]), setup)['parts']
        self.assertGreater(len(parts), 1)
        for part in parts:
            steps = part['steps']
            self.assertLessEqual(len(steps), 8)
            self.assertEqual(steps[-1]['kind'], 'pen_up')
            self.assertTrue(steps[0]['point_set']['plan_pen_up_approach'])
            for a, b in zip(steps, steps[1:]):  # a lift only ever follows a stroke; strokes start lifted or at the corner
                if b['kind'] == 'stroke' and a['kind'] == 'stroke':
                    self.assertFalse(b['point_set']['plan_pen_up_approach'])

    def test_dots_are_short_moves_toward_the_surface(self):
        setup = setup_for()
        trace = convert(example_job(setup, strokes=[[[0., 0.]]]), setup)['parts'][0]['steps'][0]['point_set']['waypoints']
        self.assertEqual(len(trace), 2)
        self.assertAlmostEqual(np.linalg.norm(np.subtract(trace[0]['xyz'], trace[1]['xyz'])), .001, places=9)

    def test_disabled_patch_and_contact_labels(self):
        setup = setup_for('cube', ['cube.top'])
        job = example_job(setup)
        with self.assertRaisesRegex(ValueError, 'inconsistent|not enabled'):
            convert(job, setup)
        contact = setup_for(mode='contact', stand_off_m=0.)
        steps = convert(example_job(contact), contact)['parts'][0]['steps']
        self.assertTrue(any(w['contact'] for w in steps[0]['point_set']['waypoints']))
        self.assertFalse(steps[0]['point_set']['waypoints'][0]['contact'])  # first segment is always pen-up

    def test_order_never_reverses_strokes(self):
        strokes = [[[0, 0], [1, 0]], [[10, 0], [11, 0]], [[1.5, 0], [2, 0]]]
        self.assertEqual(order_strokes(strokes), [0, 2, 1])


class Validation(unittest.TestCase):
    def setUp(self):
        self.setup = setup_for()
        self.catalog = catalog(self.setup)

    def test_example_files_are_valid_and_schemas_are_the_shared_copies(self):
        self.assertEqual(validate.check_job(example_job(self.setup), self.catalog), [])
        example = json.loads((INTERFACES / 'examples/drawing_job.example.json').read_text())
        self.assertEqual(validate.content_hash(example), example['content_sha256'])
        for name in ('drawing_job.v1.schema.json', 'surface_catalog.v1.schema.json'):
            self.assertEqual((validate.SCHEMAS / name).read_bytes(), (INTERFACES / name).read_bytes())
        self.assertEqual(validate.schema_errors(json.loads((INTERFACES / 'examples/surface_catalog.example.json').read_text()),
                                                'surface_catalog.v1.schema.json'), [])

    def test_broken_jobs_are_rejected_with_a_reason(self):
        cases = {
            'content_sha256': lambda j: j['strokes'][0][0].__setitem__(0, -11.),
            'catalog': lambda j: j['target'].__setitem__('catalog_version', 'old'),
            'stats': lambda j: j['stats'].__setitem__('draw_length_mm', 50.),
            'leaves the patch': lambda j: j['strokes'][0][0].__setitem__(0, 33.5),
            'decimal': lambda j: j['strokes'][0][0].__setitem__(0, -12.0001),
            '0.2 mm': lambda j: j['strokes'][2].__setitem__(1, [-14.9, -6.1]),
            'additional': lambda j: j.update(robot_xyz=[0, 0, 0]),
            'object and target.face': lambda j: j['target'].__setitem__('face', 'top'),
        }
        for expected, mutate in cases.items():
            job = example_job(self.setup)
            mutate(job)
            if expected != 'content_sha256':
                job['content_sha256'] = validate.content_hash(job)
            with self.subTest(expected=expected):
                errors = validate.check_job(job, self.catalog)
                self.assertTrue(errors)
                self.assertRegex(' '.join(errors), '(?i)' + expected)

    def test_nan_and_infinity_from_the_server_are_rejected_not_a_crash(self):
        for token in ('NaN', 'Infinity', '-Infinity'):
            job = example_job(self.setup)
            job['strokes'][0][1][0] = 1234.5
            raw = json.dumps(job).replace('1234.5', token)  # Python's parser accepts these tokens
            with self.subTest(token=token):  # the schema's bounds catch infinity; NaN fails every comparison
                self.assertRegex(' '.join(validate.check_job(json.loads(raw), self.catalog, len(raw))), 'not finite' if token == 'NaN' else 'maximum|minimum')

    def test_disabled_patch_is_rejected(self):
        disabled = copy.deepcopy(self.catalog)
        disabled['patches'][0]['enabled'] = False
        self.assertRegex(' '.join(validate.check_job(example_job(self.setup), disabled)), 'not enabled')


class Inboxes(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.inbox = Inbox(self.folder.name)

    def tearDown(self):
        self.folder.cleanup()

    def receive(self, job_id='j1', parts=2):
        self.assertTrue(self.inbox.store(job_id, b'{}', 'received'))
        self.inbox.write_conversion(job_id, [{'n': i} for i in range(parts)], dict(parts=parts))
        self.inbox.append(job_id, 'converted', '', parts=parts)
        self.inbox.append(job_id, 'awaiting_operator', '', part=1, parts=parts)

    def test_states_follow_the_job_state_machine(self):
        self.receive()
        self.assertFalse(self.inbox.store('j1', b'{}', 'received'))
        for bad in ('executing', 'completed', 'received'):
            with self.subTest(bad=bad), self.assertRaisesRegex(ValueError, 'cannot go'):
                self.inbox.append('j1', bad)
        self.inbox.append('j1', 'planning', part=1)
        self.assertIsNone(self.inbox.append('j1', 'planning', part=1))
        self.inbox.append('j1', 'executing', part=1)
        self.inbox.append('j1', 'awaiting_operator', part=1, progress=.5)
        self.assertEqual(self.inbox.next_part('j1'), 2)
        self.inbox.append('j1', 'planning', part=2)
        self.inbox.append('j1', 'plan_failed', 'No IK at /home/leo/Robot-Arm/x.json', part=2)
        self.inbox.append('j1', 'awaiting_operator', part=2)
        self.inbox.append('j1', 'planning', part=2)
        self.inbox.append('j1', 'executing', part=2)
        self.inbox.append('j1', 'completed', part=2, progress=1.)
        self.assertIsNone(self.inbox.next_part('j1'))
        events = self.inbox.events('j1')
        self.assertEqual([e['seq'] for e in events], list(range(1, len(events) + 1)))
        self.assertNotIn('/home', json.dumps(events))
        self.assertEqual(self.inbox.open_jobs(), [])
        with self.assertRaises(ValueError):
            self.inbox.append('j1', 'planning')

    def test_cancel_only_before_work_starts(self):
        self.receive('a')
        self.assertEqual(self.inbox.request_cancel('a'), 'cancelled')
        self.receive('b')
        self.inbox.append('b', 'planning', part=1)
        self.assertEqual(self.inbox.request_cancel('b'), 'notice')
        self.assertTrue(self.inbox.cancel_requested('b'))
        self.assertEqual(self.inbox.state('b'), 'planning')
        self.assertEqual(self.inbox.request_cancel('unknown'), 'unknown')

    def test_unsafe_ids_session_and_details(self):
        for bad in ('..', '.', 'a/b', '', 'x' * 65):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.inbox.folder(bad)
        self.assertEqual(self.inbox.session()['session'], 'offline')
        self.inbox.write_session('mock', 'j1')
        self.assertEqual(self.inbox.session()['session'], 'mock')
        self.assertEqual(len(clean_detail('x' * 400)), 300)
        self.assertEqual(clean_detail('failed at /tmp/a/b.json now'), 'failed at <path> now')


class FakeServer:
    """The five robot endpoints, in memory."""
    def __init__(self):
        self.queue, self.catalog, self.acks, self.stored, self.cancel, self.heartbeats, self.down = [], None, [], {}, [], [], False
        self.refuse = set()

    def put_catalog(self, catalog):
        self._check()
        self.catalog = catalog
        return 204, None

    def heartbeat(self, body):
        self._check()
        self.heartbeats.append(body)
        return 200, dict(server_time='now', cancel_job_ids=list(self.cancel))

    def next_job(self):
        self._check()
        if not self.queue:
            return 204, None
        return 200, dict(lease_id='lease-%d' % len(self.acks), lease_expires_at='later', job=self.queue.pop(0))

    def ack(self, job_id, lease_id, result, reason=''):
        self._check()
        self.acks.append((job_id, lease_id, result, reason))
        return 204, None

    def events(self, job_id, events):
        """All or nothing, like the website: a refused state stores nothing from the batch."""
        self._check()
        stored = self.events_for(job_id)
        for event in events:
            if event['seq'] > len(stored) and event['state'] in self.refuse:
                return 409, dict(error='state_conflict', seq=event['seq'])
        for event in events:
            if event['seq'] > len(stored):
                stored.append(event)
        return 204, None

    def events_for(self, job_id):
        return self.stored.setdefault(job_id, [])

    def _check(self):
        if self.down:
            raise Transient('connection refused')


class BridgeFlow(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.setup_path = Path(self.folder.name) / 'setup.json'
        self.setup_path.write_text(json.dumps(design_setup_data()))
        self.server = FakeServer()
        self.time = [0.]
        self.bridge = Bridge(self.server, Inbox(Path(self.folder.name) / 'inbox'), self.setup_path, clock=lambda: self.time[0])
        self.version = catalog(read_setup(self.setup_path))['catalog_version']

    def tearDown(self):
        self.folder.cleanup()

    def test_malformed_cancel_list_is_ignored(self):
        for cancels in (5, 'dj_x', None, {'a': 1}):
            self.server.heartbeat = lambda body, cancels=cancels: (200, dict(server_time='now', cancel_job_ids=cancels))
            self.bridge.next_heartbeat = 0.
            with self.subTest(cancels=cancels):
                self.bridge.step()
                self.assertEqual(self.bridge.backoff, 0)

    def test_job_goes_from_queue_to_awaiting_operator_once(self):
        job = example_job(read_setup(self.setup_path))
        self.server.queue.append(job)
        self.bridge.step()
        self.assertEqual(self.server.catalog['catalog_version'], self.version)
        self.assertEqual(self.server.acks, [(job['job_id'], 'lease-0', 'received', '')])
        self.assertEqual([e['state'] for e in self.server.events_for(job['job_id'])], ['converted', 'awaiting_operator'])
        self.assertTrue(self.bridge.inbox.part_path(job['job_id'], 1).exists())
        self.server.queue.append(job)  # ack lost: the server offers it again
        self.time[0] += 6
        self.bridge.step()
        self.assertEqual(self.server.acks[-1][1:], ('lease-1', 'received', ''))
        self.assertEqual(len(self.server.events_for(job['job_id'])), 2)  # not converted twice
        self.time[0] += 5
        self.bridge.step()
        self.assertEqual(self.server.heartbeats[-1]['inbox_count'], 1)
        self.bridge.inbox.append(job['job_id'], 'planning', part=1, parts=1)  # what the job window writes
        self.time[0] += 1
        self.bridge.step()
        self.assertEqual(self.server.events_for(job['job_id'])[-1]['state'], 'planning')

    def test_bad_job_is_rejected_and_cancel_is_honoured(self):
        bad = example_job(read_setup(self.setup_path))
        bad['target']['catalog_version'] = 'old'
        bad['content_sha256'] = validate.content_hash(bad)
        good = example_job(read_setup(self.setup_path), job_id='second')
        self.server.queue += [bad, good]
        self.bridge.step()
        self.time[0] += .5
        self.bridge.step()
        self.assertEqual(self.server.acks[0][2], 'rejected')
        self.assertIn('catalog', self.server.acks[0][3])
        self.server.cancel.append('second')
        self.time[0] += 11
        self.bridge.step()
        self.assertEqual(self.server.events_for('second')[-1]['state'], 'cancelled')

    def test_lost_or_late_acks_never_lose_events(self):
        job = example_job(read_setup(self.setup_path))
        self.server.queue.append(job)
        real_ack = self.server.ack
        def lost_reply(*args):
            real_ack(*args)
            raise Transient('reply lost')
        self.server.ack = lost_reply
        self.bridge.step()  # stored; the reply was lost, so nothing more this pass
        self.assertEqual(self.server.events_for(job['job_id']), [])
        self.assertEqual(self.bridge.inbox.state(job['job_id']), 'received')
        self.server.ack = lambda job_id, lease, result, reason='': (409, {'error': 'lease_expired'})
        self.time[0] = self.bridge.retry_at
        self.server.queue.append(job)  # lease expired: offered again, but this ack is late too
        self.bridge.step()
        self.assertEqual(self.bridge.inbox.state(job['job_id']), 'awaiting_operator')  # converted by the sweep
        self.assertEqual(self.server.events_for(job['job_id']), [])  # still waiting for an accepted ack
        self.server.ack = real_ack
        self.server.queue.append(job)
        self.time[0] += 6
        self.bridge.step()
        self.assertEqual([e['state'] for e in self.server.events_for(job['job_id'])], ['converted', 'awaiting_operator'])
        self.assertEqual(len(list(self.bridge.inbox.folder(job['job_id']).joinpath('parts').iterdir())), 1)

    def test_a_crash_before_conversion_is_finished_later(self):
        job = example_job(read_setup(self.setup_path))
        self.bridge.load_setup()
        self.bridge.inbox.store(job['job_id'], json.dumps(job).encode(), 'received')
        self.bridge.inbox.confirm_ack(job['job_id'])
        self.bridge.step()
        self.assertEqual([e['state'] for e in self.server.events_for(job['job_id'])], ['converted', 'awaiting_operator'])

    def test_a_refused_event_does_not_drop_the_rest_of_its_batch(self):
        job = example_job(read_setup(self.setup_path))
        self.server.queue.append(job)
        self.server.refuse = {'awaiting_operator'}
        self.bridge.step()  # converted is stored on the resend; awaiting_operator is skipped
        self.assertEqual([e['state'] for e in self.server.events_for(job['job_id'])], ['converted'])
        self.server.refuse = set()
        self.bridge.inbox.append(job['job_id'], 'planning', part=1, parts=1)
        self.time[0] += 1
        self.bridge.step()
        self.assertEqual(self.server.events_for(job['job_id'])[-1]['state'], 'planning')

    def test_network_errors_back_off(self):
        self.server.down = True
        waits = []
        for _ in range(8):
            self.bridge.step()
            waits.append(self.bridge.backoff)
            self.time[0] = self.bridge.retry_at
        self.assertEqual(waits, [1, 2, 4, 8, 16, 32, 60, 60])
        self.server.down = False
        self.bridge.step()
        self.assertEqual(self.bridge.backoff, 0)


class Handler(http.server.BaseHTTPRequestHandler):
    seen = []

    def do_GET(self):
        Handler.seen.append(dict(self.headers))
        if self.path.endswith('/jobs/next'):
            self.send_response(302)
            self.send_header('Location', 'https://elsewhere.example/steal')
            self.end_headers()
        else:
            self.send_response(503)
            self.end_headers()

    def do_POST(self):
        Handler.seen.append(dict(self.headers))
        self.rfile.read(int(self.headers['Content-Length']))
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.end_headers()
        self.wfile.write(b'{"server_time":"t","cancel_job_ids":[]}')

    def do_PUT(self):
        Handler.seen.append(dict(self.headers))
        self.rfile.read(int(self.headers['Content-Length']))
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.end_headers()
        self.wfile.write(b'[1, 2]')

    def log_message(self, *args):
        pass


class Garbled(socketserver.StreamRequestHandler):
    def handle(self):
        self.rfile.readline()
        self.wfile.write(b'NOT-HTTP garbage\r\n\r\n')


class HttpClient(unittest.TestCase):
    def setUp(self):
        Handler.seen.clear()

    def test_only_https_or_explicit_localhost(self):
        for url in ('http://example.org', 'ftp://x', 'https://user:pw@x.org', 'https://x.org/?a=1'):
            with self.subTest(url=url), self.assertRaises(ValueError):
                check_base(url, True)
        with self.assertRaises(ValueError):
            check_base('http://127.0.0.1:5000', False)
        self.assertEqual(check_base('http://127.0.0.1:5000/', True), 'http://127.0.0.1:5000')

    def test_token_header_redirects_and_server_errors(self):
        server = http.server.HTTPServer(('127.0.0.1', 0), Handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            client = Client(f'http://127.0.0.1:{server.server_port}', 'secret-token', True)
            self.assertEqual(client.heartbeat({'a': 1}), (200, {'server_time': 't', 'cancel_job_ids': []}))
            self.assertEqual(Handler.seen[-1]['Authorization'], 'Bearer secret-token')
            with self.assertRaises(Refused):
                client.next_job()
            self.assertEqual(len(Handler.seen), 2)  # the redirect target was never contacted
            with self.assertRaises(Transient):
                client.request('GET', '/other')
        finally:
            server.shutdown()

    def test_garbled_replies_are_retried_and_non_objects_refused(self):
        garbled = socketserver.TCPServer(('127.0.0.1', 0), Garbled)
        threading.Thread(target=garbled.serve_forever, daemon=True).start()
        server = http.server.HTTPServer(('127.0.0.1', 0), Handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            with self.assertRaises(Transient):  # http.client.BadStatusLine used to escape and stop the bridge
                Client(f'http://127.0.0.1:{garbled.server_address[1]}', 'secret-token', True).heartbeat({'a': 1})
            with self.assertRaisesRegex(Refused, 'not a JSON object'):
                Client(f'http://127.0.0.1:{server.server_port}', 'secret-token', True).put_catalog({'a': 1})
        finally:
            garbled.shutdown()
            server.shutdown()

    def test_token_file_must_be_private(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'token'
            path.write_text('abc\n')
            os.chmod(path, 0o644)
            with self.assertRaises(PermissionError):
                read_token(path)
            os.chmod(path, 0o600)
            self.assertEqual(read_token(path), 'abc')


if __name__ == '__main__':
    unittest.main()
