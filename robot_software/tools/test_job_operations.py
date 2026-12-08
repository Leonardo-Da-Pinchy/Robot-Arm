#!/usr/bin/python3
"""Manifest, pickup geometry and HTTPS queue tests without hardware."""
import copy,json,tempfile,unittest
from pathlib import Path
from unittest.mock import Mock,patch
import xml.etree.ElementTree as ET
import numpy as np
from pinchy_motion.job_files import normalize,read
from pinchy_motion.pickup import poses,normalize_pickup
from pinchy_jobs.library import Library,fetch_jobs,origin

ROOT=Path(__file__).resolve().parents[1]

def run():return dict(schema_version=2,job_id='run-1',name='Complete run',steps=[dict(step_id='get-pen',name='Pickup',kind='pickup',pickup=dict(holder='pen_hole_1')),dict(step_id='pause',kind='wait',duration_s=.1),dict(step_id='open',kind='release')])

class JobOperationTests(unittest.TestCase):
    def setUp(self):
        from pinchy_motion import rack_teaching as rt
        temporary=tempfile.TemporaryDirectory();self.addCleanup(temporary.cleanup)
        teaching=patch.object(rt,'PATH',Path(temporary.name)/'rack.json');teaching.start();self.addCleanup(teaching.stop)

    def test_complete_run_operations_roundtrip(self):
        d=normalize(run());self.assertEqual([s['kind'] for s in d['steps']],['pickup','wait','release']);self.assertEqual(normalize(d),d)
    def test_actions_cannot_smuggle_motion_tokens_or_hardware_qualification(self):
        for change in [dict(point_set={}),dict(duration_s=1.),dict(pickup=dict(holder='pen_hole_1',hardware_qualified=True))]:
            d=run();d['steps'][0].update(change)
            with self.assertRaises(ValueError):normalize(d)
    def test_pickup_bounds_and_contact_policy(self):
        for change in [dict(insertion_m=.11),dict(clearance_m=.01),dict(insertion_m=.07),dict(speed_m_s=.1),dict(holder='evil'),dict(stop_on_contact=False,require_contact=True)]:
            with self.assertRaises(ValueError):normalize_pickup(change)
    def test_pickup_axis_returns_exactly_up_to_same_height(self):
        root=ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot()
        for holder in ['pen_hole_1','pen_hole_2','pen_hole_3']:
            top,bottom=poses(root,dict(holder=holder))
            np.testing.assert_allclose(top[:3,:3],bottom[:3,:3]);np.testing.assert_allclose(top[:2,3],bottom[:2,3],atol=1e-10)
            self.assertAlmostEqual(top[2,3]-bottom[2,3],.06);self.assertLess(top[2,2],-.999)
    def test_library_is_complete_runs_and_never_keeps_plan_tokens(self):
        l=Library();d=run();l.put(d);d['name']='changed';self.assertEqual(l.get('run-1')['name'],'Complete run')
        l.state('run-1','preview');self.assertEqual(l.states['run-1'],'preview')
        d['plan_id']='stale'
        with self.assertRaises(ValueError):l.put(d)
    def test_https_inline_and_same_origin_downloads(self):
        d=run();fetch=Mock(side_effect=[{'jobs':[{'job_id':'run-1','url':'/job/1'}]},d])
        jobs=fetch_jobs('https://example.test/jobs','secret',fetch);self.assertEqual(jobs[0]['job_id'],'run-1');self.assertEqual(fetch.call_args.args,('https://example.test/job/1','secret'))
    def test_remote_origins_paths_ids_and_duplicates_are_rejected(self):
        for endpoint in ['http://example.test','https://user:pass@example.test/jobs','file:///etc/passwd']:
            with self.assertRaises(ValueError):origin(endpoint)
        for index in [{'jobs':[{'url':'https://evil.test/job'}]},{'jobs':[run(),run()]},{'jobs':[{'job_id':'wrong','url':'/job'}]}]:
            with self.assertRaises(ValueError):fetch_jobs('https://example.test/jobs',fetch=Mock(side_effect=[index,run()]))
    def test_untrusted_remote_point_file_is_not_opened(self):
        d=run();d['steps']=[dict(step_id='s',kind='stroke',point_file='/etc/passwd')]
        with self.assertRaises(ValueError):fetch_jobs('https://example.test/jobs',fetch=lambda *a:{'jobs':[d]})
    def test_wait_is_bounded(self):
        for value in [-1,0,11,float('nan'),True]:
            d=run();d['steps'][1]['duration_s']=value
            with self.assertRaises(ValueError):normalize(d)
    def test_automatic_pressure_requires_explicit_mode_and_checked_stroke_setup(self):
        d=read(ROOT/'src/pinchy_jobs/examples/01_two_air_strokes.json');d['steps'][0]['pressure']='regulate'
        self.assertEqual(normalize(d)['steps'][0]['pressure'],'regulate')
        d['steps'][0]['point_set']['plan_pen_up_approach']=False
        with self.assertRaisesRegex(ValueError,'pen-up approach'):normalize(d)

    def test_imported_circle_pressure_reaches_ordered_job_planner(self):
        from pinchy_motion import point_sets
        circle=point_sets.read(ROOT/'src/pinchy_motion/examples/point_sets/09_tabletop_circle_100mm.json')
        d=dict(schema_version=2,job_id='circle',steps=[dict(step_id='circle',kind='stroke',point_set=circle)])
        result=normalize(d)
        self.assertEqual(result['steps'][0]['pressure'],'regulate')
        self.assertEqual(normalize(result),result)

if __name__=='__main__':unittest.main()
