#!/usr/bin/python3
"""Selective CAD import, geometry units and guarded table preservation; offline."""
import copy,hashlib,json,math,struct,subprocess,unittest
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from test_arm_model import fk
from migrate_table_for_2026_12_02 import protected,migrate,calibrated
from pinchy_motion import table_plane
ROOT=Path(__file__).resolve().parents[1];PACKAGE=ROOT/'src/pinchy_description'
BEFORE=ROOT/'docs/validation/assembly_2026_12_04/model_before.urdf'
BASE_IMPORT=ROOT/'docs/validation/hand_v2_2026_12_05/model_before.urdf'  # Historical base-only result before the authorized EE revision.


class SelectiveAssemblyTests(unittest.TestCase):
    def test_only_whitelisted_geometry_and_fixed_frames_change(self):
        before,after=BEFORE.read_text(),BASE_IMPORT.read_text()
        self.assertEqual(protected(before),protected(after))
        root=ET.fromstring(after);self.assertNotIn('HandOpen_',after)
        self.assertEqual(float(root.find("joint[@name='pen_tip_fixed']/origin").get('xyz').split()[1]),-.151)
        self.assertEqual(root.find("joint[@name='wrist_roll']").get('type'),'revolute')
        for side,value in [('lower',-200),('upper',200)]:self.assertAlmostEqual(float(root.find("joint[@name='wrist_roll']/limit").get(side)),math.radians(value))
    def test_camera_shift_and_rack_spacing(self):
        old=fk(ET.parse(BEFORE).getroot(),{});new=fk(ET.parse(PACKAGE/'urdf/pinchy_arm.urdf').getroot(),{})
        for name in ('camera_link','camera_color_optical_frame','camera_depth_optical_frame'):
            np.testing.assert_allclose(new[name][:3,3]-old[name][:3,3],[0,-.0635,0],atol=1e-9)
            np.testing.assert_allclose(new[name][:3,:3],old[name][:3,:3],atol=1e-12)
        for i,y in enumerate([.122,.1982,.2744],1):
            np.testing.assert_allclose(new[f'pen_hole_{i}'][:3,3],[.0198353,y,.0296],atol=1e-12)
            np.testing.assert_allclose(new[f'pen_hole_{i}'][:3,2],[0,0,-1],atol=1e-9)
    def test_source_hashes_and_deterministic_rebuild(self):
        for path,sha in json.loads((PACKAGE/'cad/2026_12_02/provenance.json').read_text())['files'].items():
            self.assertEqual(hashlib.sha256((PACKAGE/path).read_bytes()).hexdigest(),sha,path)
        model=PACKAGE/'urdf/pinchy_arm.urdf';before=model.read_bytes()
        subprocess.run(['/usr/bin/python3',str(ROOT/'tools/build_arm_model.py')],check=True,capture_output=True)
        self.assertEqual(model.read_bytes(),before)
    def test_catalog_mesh_units_bounds_and_seating(self):
        data=json.loads((PACKAGE/'config/fixtures_2026_12_02.json').read_text())
        self.assertTrue(data['tracking']['retain_existing_ids']);self.assertTrue(data['tracking']['new_tag_placement_pending'])
        self.assertEqual(set(data['assets']),{'platform','cube','cylinder','plane_45_deg','quarter_pipe'})
        for name,asset in data['assets'].items():
            path=PACKAGE/asset['mesh_resource'].split('package://pinchy_description/')[1];raw=path.read_bytes();n=struct.unpack_from('<I',raw,80)[0]
            self.assertEqual(len(raw),84+50*n)
            mesh=np.frombuffer(raw,offset=84,count=n,dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')]))['vertices'].reshape(-1,3)
            np.testing.assert_allclose([mesh.min(0),mesh.max(0)],asset['source_bounds_mm'],atol=1e-6)
            np.testing.assert_allclose((mesh.max(0)-mesh.min(0))*.001,asset['dimensions_including_pegs_m'],atol=1e-8)
            self.assertFalse(asset['placement_verified'])
            if name=='platform':self.assertEqual(asset['pose_in_platform_top_frame']['xyz_m'][2],-.035)
            else:self.assertEqual(asset['source_bounds_mm'][0][2],-12.);self.assertEqual(asset['pose_in_platform_top_frame']['xyz_m'],[0,0,0])
    def test_table_migration_preserves_measurements_and_rejects_protected_changes(self):
        config=json.loads((ROOT/'calibration/arm.json').read_text());path=ROOT/'calibration/table_plane.before-base-rack-20261204.json.bak'
        if not path.exists():path=ROOT/'calibration/table_plane.json'
        data=json.loads(path.read_text());before=BEFORE.read_text();after=BASE_IMPORT.read_text()
        result=migrate(before,after,config,data)
        for key in data:
            if key!='model_signature':self.assertEqual(result[key],data[key])
        table_plane.validate(result,calibrated(after,config))
        root=ET.fromstring(after);root.find("joint[@name='pen_tip_fixed']/origin").set('xyz','0 -.166548361 .0188')
        with self.assertRaises(ValueError):migrate(before,ET.tostring(root,encoding='unicode'),config,data)
        bad=copy.deepcopy(config);bad['joints']['wrist_roll']['zero_tick']+=1
        with self.assertRaises(ValueError):migrate(before,after,bad,data)


if __name__=='__main__':unittest.main(verbosity=2)
