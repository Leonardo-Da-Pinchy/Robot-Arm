#!/usr/bin/python3
"""Teaching geometry, freshness, backups and zero-change invalidation; no hardware."""
import copy,json,math,tempfile,time,unittest,xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch,Mock
import numpy as np
from pinchy_motion import rack_teaching as rt
from pinchy_motion.pickup_teach import stable_capture
from pinchy_motion.pickup import poses,normalize_pickup
from pinchy_motion.pickup_transit import defaults,ROOT
from pinchy_motion.rack_insertion import prepare_corridor
from pinchy_motion.ik import BoundedIK
from pinchy_bringup.control_contract import JOINTS


def record(root):
    c=defaults()['rack_joint_poses']['pen_hole_3/approach']['insertion_corridor'];positions=np.asarray(c['positions']);distances=np.asarray(c['distances']);q=[positions[np.argmin(abs(distances-d))].tolist() for d in (0,.03,.06)]
    return dict(active=True,model_signature=rt.signature(root),hardware_qualified=False,snapshots={k:dict(joint_radians=p) for k,p in zip(('top','middle','bottom'),q)})

class TeachingTests(unittest.TestCase):
    def setUp(self):self.root=ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot();self.record=record(self.root);self.temp=tempfile.TemporaryDirectory();self.path=Path(self.temp.name)/'rack.json'
    def tearDown(self):self.temp.cleanup()
    def test_snapshot_freshness_stability_and_unwrapped_angles(self):
        history=[(10+i*.05,[0,0,0,0,math.radians(195),0]) for i in range(21)];sample=stable_capture(history,11);self.assertAlmostEqual(sample['joint_radians'][4],math.radians(195))
        with self.assertRaises(ValueError):stable_capture(history,12)
        history[-1][1][0]=.1
        with self.assertRaises(ValueError):stable_capture(history,11)
    def test_save_preserves_other_holders_and_backup_and_never_qualifies(self):
        rt.save_holder('pen_hole_3',self.record,self.path);rt.save_holder('pen_hole_2',dict(self.record,active=False),self.path)
        self.assertIn('pen_hole_3',rt.read(self.path)['holders']);self.assertEqual(len(list((self.path.parent/'backups').glob('*.json'))),1);self.assertFalse(rt.read(self.path)['holders']['pen_hole_3']['hardware_qualified'])
    def test_review_and_active_geometry_used_by_pickup(self):
        report=rt.review(self.root,self.record);self.assertTrue(report['planning_usable'],report);self.record['review']=report;rt.save_holder('pen_hole_3',self.record,self.path)
        with patch.object(rt,'PATH',self.path):
            settings=normalize_pickup(dict(holder='pen_hole_3'));top,bottom=poses(self.root,settings)
        expected=rt.sample_pose(self.root,self.record['snapshots']['top']);np.testing.assert_allclose(top,expected,atol=1e-8);self.assertAlmostEqual(np.linalg.norm(top[:3,3]-bottom[:3,3]),.06,places=5)
    def test_warning_acknowledgement_keeps_path_checks_and_raw_snapshots(self):
        self.record['snapshots']['middle']['joint_radians'][0]+=.02
        self.record['review']=rt.review(self.root,self.record)
        self.assertTrue(self.record['review']['warnings'])
        self.assertFalse(self.record['review']['straight_line_compatible'])
        original=copy.deepcopy(self.record['snapshots'])
        rt.save_holder('pen_hole_3',self.record,self.path)
        with self.assertRaisesRegex(ValueError,'Acknowledge'):rt.active_record(self.root,'pen_hole_3',self.path)
        self.record['warnings_accepted']=True
        rt.save_holder('pen_hole_3',self.record,self.path)
        with patch.object(rt,'PATH',self.path):
            self.assertEqual(rt.active_record(self.root,'pen_hole_3')['snapshots'],original)
            with self.assertRaisesRegex(ValueError,'no endpoint is silently projected'):poses(self.root,dict(holder='pen_hole_3'))
        self.assertFalse(rt.read(self.path)['holders']['pen_hole_3']['hardware_qualified'])
    def test_acknowledgement_cannot_accept_coincident_snapshots(self):
        self.record['snapshots']['middle']=copy.deepcopy(self.record['snapshots']['top'])
        self.record['warnings_accepted']=True
        rt.save_holder('pen_hole_3',self.record,self.path)
        with self.assertRaisesRegex(ValueError,'coincident'):rt.active_record(self.root,'pen_hole_3',self.path)
    def test_five_point_bore_fit_uses_all_points_and_reports_outlier(self):
        profile=defaults()['rack_joint_poses']['pen_hole_3/approach']['insertion_corridor'];indices=np.linspace(0,len(profile['positions'])-1,5).round().astype(int)
        samples=[dict(joint_radians=profile['positions'][int(i)]) for i in indices]
        result=rt.alignment_review(self.root,samples);self.assertTrue(result['model_consistent'],result);self.assertLess(result['max_error_m'],.00001);self.assertFalse(result['independent_physical_accuracy_verified'])
        samples[2]['joint_radians']=list(samples[2]['joint_radians']);samples[2]['joint_radians'][0]+=.08
        result=rt.alignment_review(self.root,samples);self.assertFalse(result['model_consistent']);self.assertGreater(result['max_error_m'],.002);self.assertEqual(result['worst_point'],3)
    def test_model_zero_or_joint_limit_change_rejects_active_teaching(self):
        self.record['review']=rt.review(self.root,self.record);rt.save_holder('pen_hole_3',self.record,self.path)
        self.root.find("joint[@name='pen_pitch']/limit").set('lower','-.01')
        with self.assertRaisesRegex(ValueError,'stale'):rt.active_record(self.root,'pen_hole_3',self.path)
    def test_encoder_zero_change_invalidates_the_taught_reference(self):
        control=ET.SubElement(self.root,'ros2_control');joint=ET.SubElement(control,'joint',name='pen_pitch');zero=ET.SubElement(joint,'param',name='zero_tick');zero.text='2311';ET.SubElement(joint,'param',name='direction').text='1';self.record['model_signature']=rt.signature(self.root)
        self.assertTrue(rt.review(self.root,self.record)['planning_usable']);zero.text='2312'
        with self.assertRaisesRegex(ValueError,'stale'):rt.review(self.root,self.record)
    def test_wrong_middle_and_nonfinite_snapshots_cannot_activate(self):
        self.record['snapshots']['middle']=copy.deepcopy(self.record['snapshots']['top']);self.assertFalse(rt.review(self.root,self.record)['planning_usable'])
        self.record['snapshots']['bottom']['joint_radians'][0]=float('nan')
        with self.assertRaises(ValueError):rt.review(self.root,self.record)
    def test_teaching_changes_invalidate_pending_plan_and_handling_session(self):
        from pinchy_motion import pen_handling as ph
        from test_pen_handling import server,spec
        with patch.object(rt,'PATH',self.path):
            pending=dict(rack_teaching_revision=rt.revision());s=server();ph.session_for(s,spec());rt.save_holder('pen_hole_3',dict(self.record,active=False),self.path)
            with self.assertRaisesRegex(RuntimeError,'Rack teaching changed'):rt.check_revision(pending)
            with self.assertRaisesRegex(RuntimeError,'Rack teaching changed'):ph.session_for(s,spec())
    def test_taught_middle_and_bottom_seed_continuous_checked_branch(self):
        report=rt.review(self.root,self.record);self.record['review']=report;rt.save_holder('pen_hole_3',self.record,self.path)
        limits={j.get('name'):dict(lower=float(j.find('limit').get('lower')),upper=float(j.find('limit').get('upper')),velocity=1.6,acceleration=6.9) for j in self.root.findall("joint[@type='revolute']")};solver=BoundedIK(self.root,limits)
        server=type('Server',(),{})();server.root=self.root;server.limits=limits;server.ik_solver=solver;server.valid=lambda q:None;server.validate_states=Mock();server.stop_requested=False;server.model_changed=False
        with patch.object(rt,'PATH',self.path):
            d=normalize_pickup(dict(holder='pen_hole_3'));c=prepare_corridor(server,self.record['snapshots']['top']['joint_radians'],d)
        self.assertGreater(len(c['positions']),50);server.validate_states.assert_called();self.assertFalse(self.record['hardware_qualified'])
if __name__=='__main__':unittest.main()
