"""Provenance and standalone fixture resources for the owner-supplied export."""
import hashlib,json,math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

PACKAGE=Path(__file__).resolve().parents[1]/'src/pinchy_description'


class DrawingObjectTests(unittest.TestCase):
    def test_imported_sources_and_generated_urdfs_match_manifest(self):
        manifest=json.loads((PACKAGE/'cad/2026_12_08_objects/provenance.json').read_text())
        for path,expected in {**manifest['source_files'],**manifest['generated_files']}.items():
            self.assertEqual(hashlib.sha256((PACKAGE/path).read_bytes()).hexdigest(),expected,path)

    def test_all_six_standalone_objects_resolve_their_meshes(self):
        catalog=json.loads((PACKAGE/'config/fixtures_2026_12_08.json').read_text())
        self.assertEqual(set(catalog['objects']),{'platform','cube','cylinder','plane_45deg','quarter_pipe','mug'})
        for row in catalog['objects'].values():
            model=ET.parse(PACKAGE/row['standalone_urdf']).getroot()
            for mesh in model.findall('.//mesh'):
                uri=mesh.get('filename');self.assertTrue(uri.startswith('package://pinchy_description/'))
                self.assertTrue((PACKAGE/uri.removeprefix('package://pinchy_description/')).is_file())
        self.assertEqual(catalog['objects']['mug']['source_bounds_mm'],[[-60.,-60.,-12.],[94.,60.,150.]])

    def test_assets_do_not_weld_objects_to_arm_or_lose_wrist_override(self):
        root=ET.parse(PACKAGE/'urdf/pinchy_arm.urdf').getroot()
        self.assertIsNone(root.find("link[@name='drawing_platform']"))
        wrist=root.find("joint[@name='wrist_roll']");self.assertEqual(wrist.get('type'),'revolute')
        self.assertAlmostEqual(float(wrist.find('limit').get('lower')),math.radians(-200))
        self.assertAlmostEqual(float(wrist.find('limit').get('upper')),math.radians(200))
        self.assertIsNotNone(root.find("pinchy_payload/collision[@name='standard_sharpie_body']"))


if __name__=='__main__':unittest.main()
