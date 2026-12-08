#!/usr/bin/python3
"""Payload state separation, preview binding and exact reference migration."""
import copy,json,tempfile,unittest,xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
from moveit_msgs.msg import RobotState,CollisionObject,RobotTrajectory
from pinchy_motion import tool_payload as p
from pinchy_motion.pickup_transit import ROOT
from pinchy_motion.server import MotionServer
from migrate_payload_references import verify,migrate

class PayloadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text();cls.before=(ROOT/'docs/validation/pickup_payload_2026_12_07/model_before.urdf').read_text()
    def test_unknown_and_loaded_preserve_pen_but_confirmed_empty_context_removes_it(self):
        s=NS(model=self.model,pen_inventory=dict(held=None));loaded=p.state(s,RobotState());obj=loaded.attached_collision_objects[0]
        self.assertEqual(obj.object.operation,CollisionObject.ADD);self.assertEqual(len(obj.object.meshes),1);self.assertEqual(len(obj.object.primitives),1)
        self.assertEqual(obj.touch_links,['pen_holder_link','wrist_roll_link'])
        t=p.begin('empty')
        try:
            bare=p.state(s,RobotState());self.assertEqual(bare.attached_collision_objects[0].object.operation,CollisionObject.REMOVE)
            self.assertTrue(bare.is_diff)
        finally:p.end(t)
        self.assertEqual(p.state(s,RobotState()).attached_collision_objects[0].object.operation,CollisionObject.ADD)
    def test_fixed_extraction_omits_only_pen_and_resets_to_loaded(self):
        s=NS(model=self.model);context=p.begin('vertical_extract')
        try:
            state=p.state(s,RobotState());self.assertEqual(len(state.attached_collision_objects),1);self.assertEqual(state.attached_collision_objects[0].object.id,p.PAYLOAD_ID);self.assertEqual(state.attached_collision_objects[0].object.operation,CollisionObject.REMOVE)
            self.assertNotEqual(p.mode(s),'empty')
        finally:p.end(context)
        self.assertEqual(p.mode(s),'loaded');self.assertEqual(p.state(s,RobotState()).attached_collision_objects[0].object.operation,CollisionObject.ADD)
    def test_scoped_empty_context_does_not_leak_to_other_threads(self):
        t=p.begin('empty')
        try:
            with ThreadPoolExecutor(1) as pool:self.assertEqual(pool.submit(p.mode,NS()).result(),'loaded')
            self.assertEqual(p.mode(NS()),'empty')
        finally:p.end(t)
    def test_shape_cache_cannot_be_mutated_through_requests(self):
        a=p.state(NS(model=self.model),RobotState());a.attached_collision_objects[0].object.meshes.clear()
        self.assertEqual(len(p.state(NS(model=self.model),RobotState()).attached_collision_objects[0].object.meshes),1)
    def test_old_model_cannot_silently_plan_bare(self):
        t=p.begin('empty')
        try:
            with self.assertRaisesRegex(ValueError,'updated payload model'):p.state(NS(model=self.before),RobotState())
        finally:p.end(t)
    def test_preview_digest_distinguishes_empty_and_loaded(self):
        s=NS(model=self.model);s.validation_digest=MotionServer.validation_digest.__get__(s)
        loaded=s.validation_digest(RobotTrajectory(),'scene');t=p.begin('empty')
        try:self.assertNotEqual(loaded,s.validation_digest(RobotTrajectory(),'scene'))
        finally:p.end(t)
    def test_exact_relocation_accepts_but_rejects_changed_geometry_or_limits(self):
        verify(self.before,self.model)
        for xpath,attribute in [("joint[@name='pen_pitch']/limit",'lower'),("link[@name='pen_holder_link']/collision/origin",'xyz'),("pinchy_payload/collision/geometry/mesh",'scale')]:
            root=ET.fromstring(self.model);root.find(xpath).set(attribute,'0 0 0' if attribute in ('xyz','scale') else '-1')
            with self.assertRaises(ValueError):verify(self.before,ET.tostring(root,encoding='unicode'))
    def test_reference_migration_preserves_raw_samples_and_rejects_zero_changes(self):
        folder=ROOT/'docs/validation/pickup_payload_2026_12_07'
        table=json.loads((folder/'table_plane_before.json').read_text());rack=json.loads((folder/'rack_teaching_before.json').read_text());config=json.loads((ROOT/'calibration/arm.json').read_text())
        a,b=migrate(self.before,self.model,config,table,rack)
        self.assertEqual(a['samples'],table['samples']);self.assertEqual(a['fit'],table['fit']);self.assertEqual(a['contact'],table['contact']);self.assertEqual(a['activated'],table['activated'])
        for h in rack['holders']:
            self.assertEqual(b['holders'][h]['snapshots'],rack['holders'][h]['snapshots']);self.assertEqual(b['holders'][h]['active'],rack['holders'][h]['active']);self.assertFalse(b['holders'][h]['hardware_qualified'])
        config['joints']['pen_pitch']['zero_tick']+=1
        with self.assertRaisesRegex(ValueError,'Model/zero'):migrate(self.before,self.model,config,table,rack)
    def test_inventory_change_blocks_dispatch_and_context_does_not_leak(self):
        from test_execution_preview import PreviewTests
        fixture=PreviewTests();s,r,h,events=fixture.gateway();s.pen_inventory=dict(held=0,source='operator_confirmation')
        r.update(pen_handling=dict(kind='touch'),payload_mode='empty',payload_inventory_signature=p.inventory_signature(s))
        t=p.begin('empty')
        try:r['validation_digest']=s.validation_digest(r['trajectory'],'scene')
        finally:p.end(t)
        s.pen_inventory=dict(held=None,source='external_grabber_command_or_restart')
        result=s.execute(h);self.assertNotIn('dispatch',events);self.assertIn('inventory changed',result.message);self.assertEqual(p.mode(s),'loaded')
    def test_verified_scene_reuses_geometry_but_missing_or_changed_payload_blocks(self):
        s=NS(model=self.model);scene=NS(robot_state=NS(attached_collision_objects=[copy.deepcopy(p.payload(self.model))]))
        p.verify_scene(s,scene);self.assertTrue(s.payload_scene_verified)
        self.assertEqual(p.state(s,RobotState()).attached_collision_objects,[])
        scene.robot_state.attached_collision_objects[0].object.primitives[0].dimensions[0]+=.001
        with self.assertRaisesRegex(RuntimeError,'payload changed'):p.verify_scene(s,scene)
        self.assertFalse(s.payload_scene_verified)
        scene.robot_state.attached_collision_objects=[]
        with self.assertRaisesRegex(RuntimeError,'disappeared'):p.verify_scene(s,scene)
    def test_inventory_signature_changes_on_external_command_and_confirmation(self):
        s=NS(pen_inventory=dict(held=0,source='operator_confirmation'));before=p.inventory_signature(s);s.pen_inventory=dict(held=None,source='external_grabber_command_or_restart');self.assertNotEqual(before,p.inventory_signature(s))
if __name__=='__main__':unittest.main()
