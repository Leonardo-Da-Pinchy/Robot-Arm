#!/usr/bin/python3
"""Dec4 V2 source assets and registration (history).

The live model uses the Dec 6 V4 hand since 2026-12-06; its model, TCP and
table-migration checks are in test_hand_v4_model.py.
"""
import hashlib,json,subprocess,unittest
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from build_hand_v2_assets import read_stl
ROOT=Path(__file__).resolve().parents[1];PACKAGE=ROOT/'src/pinchy_description';CAD=PACKAGE/'cad/2026_12_04_hand_v2';EVIDENCE=ROOT/'docs/validation/hand_v2_2026_12_05'


class HandV2Tests(unittest.TestCase):
    def setUp(self):
        self.model=(PACKAGE/'urdf/pinchy_arm.urdf').read_text();self.root=ET.fromstring(self.model);self.before=(EVIDENCE/'model_before.urdf').read_text();self.registration=json.loads((CAD/'registration.json').read_text())
    def test_source_provenance_units_and_deterministic_rebuild(self):
        manifest=json.loads((CAD/'provenance.json').read_text())
        for path,expected in {**manifest['files'],**manifest['generated_files']}.items():self.assertEqual(hashlib.sha256((PACKAGE/path).read_bytes()).hexdigest(),expected)
        previous={path:(PACKAGE/path).read_bytes() for path in manifest['generated_files']}
        subprocess.run(['/usr/bin/python3',str(ROOT/'tools/build_hand_v2_assets.py')],check=True,capture_output=True)
        for path,expected in previous.items():self.assertEqual((PACKAGE/path).read_bytes(),expected)
        subprocess.run(['/usr/bin/python3',str(ROOT/'tools/build_arm_model.py')],check=True,capture_output=True)
        self.assertEqual((PACKAGE/'urdf/pinchy_arm.urdf').read_text(),self.model)
        for mesh in self.root.findall("link[@name='pen_holder_link']/.//mesh"):self.assertEqual(mesh.get('scale'),'0.001 0.001 0.001')
    def test_wrist_interface_registration_evidence(self):
        proof=self.registration['mount_evidence'];self.assertEqual(proof['vertices_per_interface'],1271)
        self.assertLess(proof['maximum_symmetric_vertex_error_mm'],.0001)
        self.assertEqual(self.registration['bare_contact_xyz_m'],[0,-.087,.0188])
    def test_localized_pen_and_rotary_collision_envelope(self):
        v=read_stl(PACKAGE/'meshes/2026_12_04_hand_v2/sharpie_tip_local.stl').reshape(-1,3)
        self.assertAlmostEqual(v[:,2].max(),0.,places=7);self.assertAlmostEqual(v[:,2].min(),-124.5,places=5)
        selected=read_stl(CAD/'source/keys/Key_1.stl').reshape(-1,3)
        envelope=self.registration['key_collision'];self.assertGreater(envelope['radius_mm'],np.linalg.norm(selected[:,:2],axis=1).max())
        self.assertGreater(envelope['length_mm'],selected[:,2].ptp())
        body=read_stl(PACKAGE/'meshes/2026_12_04_hand_v2/hand_body.stl').reshape(-1,3)
        self.assertGreaterEqual(body[:,2].min(),-3.)  # Actual pen omitted from hand body.
        self.assertFalse(json.loads((PACKAGE/'config/active_tool.json').read_text())['physical_tip_verified'])


if __name__=='__main__':unittest.main(verbosity=2)
