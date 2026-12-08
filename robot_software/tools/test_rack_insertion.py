#!/usr/bin/python3
"""Actual-model corridor reuse, malformed/stale data and collision rejection."""
import copy,json,tempfile,unittest,xml.etree.ElementTree as ET
from types import SimpleNamespace as NS
from pathlib import Path
from pinchy_motion import rack_teaching as rt
from unittest.mock import Mock,patch
import numpy as np
from pinchy_motion.rack_insertion import prepare_corridor,check_corridor,axial_path
from pinchy_motion.pickup import poses,normalize_pickup
from pinchy_motion.pickup_transit import ROOT,defaults
from pinchy_motion.ik import BoundedIK
from pinchy_bringup.control_contract import JOINTS
from pinchy_motion.geometry import sampled_positions
from migrate_table_for_pen_collision import migrate

class RackInsertionTests(unittest.TestCase):
    def setUp(self):
        temporary=tempfile.TemporaryDirectory();self.addCleanup(temporary.cleanup)
        teaching=patch.object(rt,'PATH',Path(temporary.name)/'rack.json');teaching.start();self.addCleanup(teaching.stop)

    def fixture(self):
        root=ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot();c=json.loads((ROOT/'calibration/arm.json').read_text())['joints']
        limits={n:dict(lower=c[n]['min_radians'],upper=c[n]['max_radians'],velocity=c[n]['max_velocity'],acceleration=6.95) for n in JOINTS}
        solver=BoundedIK(root,limits)
        def valid(q):
            if any(not limits[n]['lower']<=v<=limits[n]['upper'] for n,v in zip(JOINTS,q)):raise ValueError('limits')
        return NS(root=root,ik_solver=solver,limits=limits,valid=valid,validate_states=Mock(),stop_requested=False,model_changed=False)
    def data(self,h='pen_hole_3'):
        s=self.fixture();settings=normalize_pickup(dict(holder=h));record=defaults()['rack_joint_poses'][h+'/approach']['insertion_corridor'];return s,settings,record
    def test_all_saved_full_depth_corridors_match_actual_geometry(self):
        for h in ('pen_hole_1','pen_hole_2','pen_hole_3'):
            s,d,r=self.data(h);top,bottom=poses(s.root,d);check_corridor(s,r,top,bottom);self.assertAlmostEqual(r['distances'][-1],.06)
    def test_cached_branch_rechecks_collision_and_does_not_search_ik(self):
        s,d,r=self.data();s.ik_solver.search=Mock(side_effect=AssertionError('unexpected IK'));p=prepare_corridor(s,r['positions'][0],d,r)
        self.assertIs(p,r);self.assertGreaterEqual(s.validate_states.call_count,2)
    def test_new_obstacle_cannot_be_hidden_in_corridor_cache(self):
        s,d,r=self.data();s.validate_states.side_effect=ValueError('new rack obstacle')
        with self.assertRaisesRegex(ValueError,'new rack obstacle'):check_corridor(s,r,*poses(s.root,d))
    def test_changed_tool_or_corrupt_joint_data_rejected(self):
        s,d,r=self.data();r=copy.deepcopy(r);r['positions'][10][0]+=.1
        with self.assertRaisesRegex(ValueError,'no longer matches'):check_corridor(s,r,*poses(s.root,d))
        r['positions'][10][0]=float('nan')
        with self.assertRaisesRegex(ValueError,'geometry changed'):check_corridor(s,r,*poses(s.root,d))
    def test_sensor_stop_midway_can_use_same_branch_to_full_end(self):
        s,d,r=self.data();q=r['positions'][25];target=poses(s.root,d)[1];path=axial_path(s,q,target,d,r,.002)
        self.assertLess(np.linalg.norm(s.ik_solver.evaluate(path.joint_trajectory.points[-1].positions)[0][:3,3]-target[:3,3]),.000002)
        self.assertTrue(len(list(sampled_positions(path)))>100)
    def test_exact_trajectory_proof_is_limited_to_one_preview_and_stop_still_works(self):
        s,d,r=self.data();s.request_id='one';s.model='current';s.validation_digest=lambda path,scene:(str(path),scene);s.joint_validation_context=dict(request_id='one',model='current',scene='rack',checked=set());target=poses(s.root,d)[1]
        axial_path(s,r['positions'][0],target,d,r,.002);calls=s.validate_states.call_count
        axial_path(s,r['positions'][0],target,d,r,.002);self.assertEqual(s.validate_states.call_count,calls)
        s.request_id='two';axial_path(s,r['positions'][0],target,d,r,.002);self.assertGreater(s.validate_states.call_count,calls)
        s.stop_requested=True
        with self.assertRaisesRegex(RuntimeError,'Stopped'):axial_path(s,r['positions'][0],target,d,r,.002)
    def test_contact_extraction_reuses_branch_and_exact_original_joint_endpoint(self):
        from pinchy_motion.pen_handling import extraction
        s,d,r=self.data();anchors=dict(pickup_top_q=r['positions'][0],pickup_bottom=poses(s.root,d)[1],pickup_corridor=r)
        path=extraction(s,r['positions'][20],anchors,d)
        np.testing.assert_allclose(path.joint_trajectory.points[-1].positions,r['positions'][0],atol=1e-9)
        self.assertLess(len(path.joint_trajectory.points),100)
    def test_table_migration_preserves_measurements_rejects_zero_or_unrelated_shape(self):
        folder=ROOT/'docs/validation/rack_insertion_2026_12_07';before=(folder/'model_before.urdf').read_text();after=(ROOT/'docs/validation/pickup_payload_2026_12_07/model_before.urdf').read_text();config=json.loads((folder/'arm_before_fine_tuning.json').read_text());data=json.loads((folder/'table_before.json').read_text());result=migrate(before,after,config,data)
        for key in data:
            if key!='model_signature':self.assertEqual(result[key],data[key])
        bad=copy.deepcopy(config);bad['joints']['pen_pitch']['zero_tick']+=1
        with self.assertRaises(ValueError):migrate(before,after,bad,data)
        root=ET.fromstring(after);root.find("link[@name='base_link']/collision/origin").set('xyz','0 0 0')
        with self.assertRaises(ValueError):migrate(before,ET.tostring(root,encoding='unicode'),config,data)
    def test_model_pen_collision_matches_supplier_visual_and_keeps_tail_envelope(self):
        from test_arm_model import transform
        s=self.fixture();holder=s.root.find("link[@name='pen_holder_link']");shape=s.root.find("pinchy_payload/collision[@name='standard_sharpie_body']");visual=s.root.find("link[@name='pen_tip']/visual")
        self.assertEqual(shape.find('geometry/mesh').attrib,visual.find('geometry/mesh').attrib)
        desired=transform(s.root.find("joint[@name='pen_tip_fixed']/origin"))@transform(visual.find('origin'));np.testing.assert_allclose(transform(shape.find('origin')),desired,atol=1e-8)
        tail=s.root.find("pinchy_payload/collision[@name='standard_sharpie_tail_envelope']/geometry/cylinder");self.assertAlmostEqual(float(tail.get('radius')),.0065)
if __name__=='__main__':unittest.main()
