#!/usr/bin/python3
import copy,json,tempfile,unittest
import numpy as np
from scipy.spatial.transform import Rotation
from pathlib import Path
from pinchy_motion import job_files

ROOT=Path(__file__).resolve().parents[1]


class JobFileTests(unittest.TestCase):
    def example(self):return job_files.read(ROOT/'src/pinchy_jobs/examples/01_two_air_strokes.json')
    def test_roundtrip_preserves_strokes_lifts_and_explicit_speed_bands(self):
        data=self.example();self.assertEqual(len(data['steps']),4)
        self.assertEqual([s['kind'] for s in data['steps']],['stroke','pen_up','stroke','pen_up'])
        for step in data['steps']:self.assertEqual(step['point_set']['tcp_min_speed_m_s'],.004 if step['kind']=='stroke' else 0.)
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'job.json';job_files.write(path,data);saved=job_files.read(path)
            for first,last in zip(data['steps'],saved['steps']):
                for key in ('step_id','name','kind'):self.assertEqual(first[key],last[key])
                for a,b in zip(first['point_set']['waypoints'],last['point_set']['waypoints']):
                    np.testing.assert_allclose(a['xyz'],b['xyz'],atol=1e-12)
                    np.testing.assert_allclose(Rotation.from_euler('xyz',a['rpy_deg'],degrees=True).as_matrix(),Rotation.from_euler('xyz',b['rpy_deg'],degrees=True).as_matrix(),atol=1e-12)
                    self.assertEqual(a['contact'],b['contact'])
    def test_job_settings_apply_to_strokes_without_a_false_positive_lift_floor(self):
        data=self.example();data['settings']=dict(tcp_min_speed_m_s=.006,tcp_speed_m_s=.020,joint_speed_deg_s=25.)
        saved=job_files.normalize(data)
        for step in saved['steps']:
            self.assertEqual(step['point_set']['tcp_min_speed_m_s'],.006 if step['kind']=='stroke' else 0.)
            self.assertEqual(step['point_set']['joint_speed_deg_s'],25.)
        data['settings']['tcp_min_speed_m_s']=.03
        with self.assertRaises(ValueError):job_files.normalize(data)
    def test_square_files_are_one_job_with_eight_explicit_steps(self):
        data=job_files.read(ROOT/'docs/validation/feasibility/tabletop_paper_2026_11_24/retired_examples/02_requested_tabletop_square.json')
        self.assertEqual(len(data['steps']),8)
        self.assertEqual([s['kind'] for s in data['steps']],['stroke','pen_up']*4)
        self.assertTrue(all('point_file' not in s for s in data['steps']))
    def test_packaged_square_is_portable_without_sibling_source_directories(self):
        source=ROOT/'docs/validation/feasibility/tabletop_paper_2026_11_24/retired_examples/02_requested_tabletop_square.json'
        with tempfile.TemporaryDirectory() as td:
            target=Path(td)/'square.json';target.write_bytes(source.read_bytes())
            self.assertEqual(len(job_files.read(target)['steps']),8)

    def test_unknown_actions_duplicates_tokens_and_server_paths_are_rejected(self):
        for mutate in [lambda j:j.update(plan_id='old'),lambda j:j['steps'][1].update(step_id=j['steps'][0]['step_id']),
                       lambda j:j['steps'][0].update(kind='shell'),lambda j:j['steps'][0].update(point_file='/etc/passwd'),
                       lambda j:j.update(settings={'enforce_tcp_speed':False})]:
            data=self.example();mutate(data)
            with self.assertRaises(ValueError):job_files.normalize(data)
    def test_resource_and_pen_up_contact_limits_are_explicit(self):
        data=self.example();data['steps']*=17
        with self.assertRaisesRegex(ValueError,'1..64'):job_files.normalize(data)
        data=self.example();base=data['steps'];data['steps']=[]
        for copy_index in range(16):
            for step in base:data['steps'].append(dict(step,step_id=f"{step['step_id']}-{copy_index}"))
        self.assertEqual(len(job_files.normalize(data)['steps']),64)
        data=self.example();data['steps'][1]['point_set']['waypoints'][0]['contact']=True
        with self.assertRaisesRegex(ValueError,'Pen-up'):job_files.normalize(data)
        data=self.example();data['steps'][0]['point_set']['style']='visits'
        with self.assertRaisesRegex(ValueError,'continuous'):job_files.normalize(data)


if __name__=='__main__':unittest.main()
