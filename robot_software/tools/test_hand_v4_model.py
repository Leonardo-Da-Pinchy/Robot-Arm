#!/usr/bin/python3
"""Dec 6 V4 hand: source provenance, protected chain, TCP/Mini, key envelope, table migration."""
import copy,hashlib,json,subprocess,unittest
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from build_hand_v4_assets import read_stl
from migrate_table_for_hand_v4 import protected,migrate
from test_arm_model import fk,transform
ROOT=Path(__file__).resolve().parents[1];PACKAGE=ROOT/'src/pinchy_description';CAD=PACKAGE/'cad/2026_12_06_hand_v4';EVIDENCE=ROOT/'docs/validation/hand_v4_2026_12_06'


class HandV4Tests(unittest.TestCase):
    def setUp(self):
        self.model=(PACKAGE/'urdf/pinchy_arm.urdf').read_text();self.root=ET.fromstring(self.model)
        self.before=(EVIDENCE/'model_before.urdf').read_text();self.source=ET.parse(CAD/'so101_pen_arm.urdf').getroot()
        self.registration=json.loads((CAD/'registration.json').read_text())

    def test_only_hand_geometry_inertial_and_tips_change(self):
        from migrate_payload_references import verify
        historical=(ROOT/'docs/validation/pickup_payload_2026_12_07/model_before.urdf').read_text();verify(historical,self.model)
        self.assertEqual(protected(self.before),protected(historical))
        holder=self.root.find("link[@name='pen_holder_link']")
        self.assertTrue(all('/2026_12_06_hand_v4/' in m.get('filename') for m in holder.findall('.//mesh')))
        self.assertTrue(all(m.get('scale')=='0.001 0.001 0.001' for m in holder.findall('.//mesh')))
        names={Path(m.get('filename')).name for m in holder.findall('visual/geometry/mesh')}
        self.assertEqual(names,{p.name for p in (PACKAGE/'meshes/2026_12_06_hand_v4').glob('HandV4_*.stl')})
        collided={Path(m.get('filename')).name for m in holder.findall('collision/geometry/mesh')}
        self.assertFalse(collided&set(self.registration['key_collision']['parts']))
        self.assertIsNotNone(holder.find("collision[@name='key_rotary_envelope']"))
        self.assertIsNotNone(self.root.find("pinchy_payload/collision[@name='standard_sharpie_body']"))
        self.assertEqual(float(holder.find('inertial/mass').get('value')),.0861)
        limits=self.root.find("joint[@name='wrist_roll']/limit")
        np.testing.assert_allclose([float(limits.get(k)) for k in ['lower','upper']],np.radians([-200,200]))

    def test_source_provenance_and_deterministic_rebuild(self):
        manifest=json.loads((CAD/'provenance.json').read_text())
        for path,expected in {**manifest['files'],**manifest['generated_files']}.items():self.assertEqual(hashlib.sha256((PACKAGE/path).read_bytes()).hexdigest(),expected,path)
        registration=(CAD/'registration.json').read_bytes()
        subprocess.run(['/usr/bin/python3',str(ROOT/'tools/build_hand_v4_assets.py')],check=True,capture_output=True)
        self.assertEqual((CAD/'registration.json').read_bytes(),registration)
        subprocess.run(['/usr/bin/python3',str(ROOT/'tools/build_arm_model.py')],check=True,capture_output=True)
        self.assertEqual((PACKAGE/'urdf/pinchy_arm.urdf').read_text(),self.model)

    def test_frames_match_v4_export_and_previous_chain_at_107_poses(self):
        names=[j.get('name') for j in self.root.findall("joint[@type='revolute']")]
        limits=np.array([[float(self.root.find(f"joint[@name='{n}']/limit").get(k)) for k in ['lower','upper']] for n in names])
        old=ET.fromstring(self.before)
        poses=[np.zeros(6),limits[:,0],limits[:,1],*[np.array([0,0,0,0,0,x]) for x in [0,.5,1.,1.7]],*np.random.default_rng(61).uniform(limits[:,0],limits[:,1],(100,6))]
        for q in poses:
            positions=dict(zip(names,q));current,previous,source=fk(self.root,positions),fk(old,positions),fk(self.source,positions)
            for link in previous:
                if link in ('pen_tip','pen_tip_mini','pointer_tip'):continue
                np.testing.assert_allclose(current[link],previous[link],atol=1e-13)
            for link in source:
                np.testing.assert_allclose(current[link],source[link],atol=1e-9)
            np.testing.assert_allclose(current['pointer_tip'],current['pen_tip'],atol=1e-13)
        np.testing.assert_allclose(fk(self.root,{})['pen_tip'][:3,3],[.48318,-.00116,.25455],atol=1e-5)  # README value

    def test_key_envelope_contains_rotating_parts_at_any_angle(self):
        envelope=self.registration['key_collision'];cx,cy,cz=envelope['center_assembly_mm']
        parts=np.vstack([read_stl(PACKAGE/'meshes/2026_12_06_hand_v4'/n).reshape(-1,3) for n in envelope['parts']])
        self.assertLess(np.linalg.norm(parts[:,:2]-[cx,cy],axis=1).max(),envelope['radius_mm'])
        self.assertLess(np.abs(parts[:,2]-cz).max(),envelope['length_mm']/2)
        holder=self.root.find("link[@name='pen_holder_link']");pose=transform(holder.find("visual[@name='hand_v4_screw']/origin"))
        cylinder=transform(holder.find("collision[@name='key_rotary_envelope']/origin"))
        np.testing.assert_allclose(cylinder[:3,3],(pose@np.r_[np.array([cx,cy,cz])*.001,1])[:3],atol=1e-9)
        self.assertAlmostEqual(abs(cylinder[:3,2]@(pose[:3,:3]@[0,0,1])),1.,places=12)  # cylinder axis = FS90 shaft (either sign)
        self.assertFalse(json.loads((PACKAGE/'config/active_tool.json').read_text())['physical_tip_verified'])

    def test_table_migration_keeps_raw_fit_but_rejects_chain_zero_or_face_changes(self):
        config=json.loads((ROOT/'calibration/arm.json').read_text());data=json.loads((EVIDENCE/'table_before.json').read_text())
        # The recorded November/December source predates the owner's later
        # encoder-zero/limit edits. Test migration with a self-consistent input
        # profile; changing a zero after signing is still rejected below.
        from migrate_table_for_2026_12_02 import calibrated
        from pinchy_motion.table_plane import model_signature
        data['model_signature']=model_signature(calibrated(self.before,config))
        historical=(ROOT/'docs/validation/pickup_payload_2026_12_07/model_before.urdf').read_text()
        result=migrate(self.before,historical,config,data,self.registration)
        for key in data:
            if key!='model_signature':self.assertEqual(result[key],data[key])
        self.assertEqual(result['model_signature'],model_signature(calibrated(historical,config)))
        self.assertEqual(json.loads((ROOT/'calibration/table_plane.json').read_text())['model_signature'],model_signature(calibrated(self.model,config)))
        root=ET.fromstring(historical);root.find("joint[@name='shoulder_lift']/origin").set('xyz','0 0 0')
        with self.assertRaises(ValueError):migrate(self.before,ET.tostring(root,encoding='unicode'),config,data,self.registration)
        wrong=copy.deepcopy(config);wrong['joints']['wrist_roll']['zero_tick']+=1
        with self.assertRaises(ValueError):migrate(self.before,historical,wrong,data,self.registration)
        wrong=copy.deepcopy(self.registration);wrong['bare_contact_xyz_m'][1]-=.001
        with self.assertRaises(ValueError):migrate(self.before,historical,config,data,wrong)


if __name__=='__main__':unittest.main(verbosity=2)
