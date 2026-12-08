#!/usr/bin/python3
"""Owner top-reference geometry, retimed descent/extraction; no hardware access."""
import copy,json,tempfile,unittest,xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
from pinchy_motion import rack_teaching as rt
from pinchy_motion.pickup import normalize_pickup,poses,qualified
from pinchy_motion.rack_insertion import prepare_corridor,axial_path,check_corridor
from pinchy_motion.pen_handling import extraction
from pinchy_motion.geometry import sampled_positions
from pinchy_motion.ik import BoundedIK
from pinchy_motion.pickup_transit import ROOT
from pinchy_bringup.control_contract import model_limits
from table_limit_compatibility import calibrated

class VerticalPickup(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        patcher=patch.object(rt,'PATH',Path(self.temp.name)/'rack.json');patcher.start();self.addCleanup(patcher.stop)
        folder=ROOT/'docs/validation/vertical_pickup_2026_12_07'
        self.owner=json.loads((folder/'owner_captures_before.json').read_text())
        self.root=ET.fromstring(calibrated((ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text(),json.loads((folder/'arm_reference.json').read_text())))
        from migrate_payload_references import verify
        verify((ROOT/'docs/validation/pickup_payload_2026_12_07/model_before.urdf').read_text(),(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text())
        for r in self.owner['holders'].values():r['model_signature']=rt.signature(self.root)
        self.limits=model_limits(self.root);self.solver=BoundedIK(self.root,self.limits)
        def valid(q):
            for v,l in zip(q,self.limits.values()):
                if not l['lower']<=v<=l['upper']:raise ValueError('limit')
        self.server=NS(root=self.root,limits=self.limits,ik_solver=self.solver,valid=valid,validate_states=lambda states,*a:[valid(q) for q in states],stop_requested=False,model_changed=False)
    def activate(self,holder):
        r=copy.deepcopy(self.owner['holders'][holder]);r.update(active=True,warnings_accepted=True,planning_mode='top_vertical',vertical_span_m=rt.vertical_span(self.root,r),approach_above_m=.020);rt.save_holder(holder,r);return r
    def test_three_real_top_references_full_and_partial_extraction(self):
        for holder in self.owner['holders']:
            r=self.activate(holder);d=normalize_pickup(dict(holder=holder));top,bottom=poses(self.root,d);reference=rt.sample_pose(self.root,r['snapshots']['top'])
            from pinchy_motion.pickup_setup import markers
            self.assertIn('20 mm above saved TOP',markers(self.root,d).markers[2].text)
            np.testing.assert_allclose(top[:2,3],reference[:2,3]);np.testing.assert_allclose(top[:3,:3],reference[:3,:3]);self.assertAlmostEqual(top[2,3]-reference[2,3],.020)
            self.assertAlmostEqual(bottom[2,3],rt.sample_pose(self.root,r['snapshots']['bottom'])[2,3]);np.testing.assert_allclose(bottom[:2,3],reference[:2,3])
            q=self.solver.search(top,r['snapshots']['top']['joint_radians'],'tool_axis',budget=.5,attempts=4,position_tolerance=1e-6,angle_tolerance=1e-5);self.assertIsNotNone(q)
            self.assertLess(np.max(np.abs(np.asarray(q)-r['snapshots']['top']['joint_radians'])),.15)
            corridor=prepare_corridor(self.server,q,d)
            for i in (-1,len(corridor['positions'])//2):
                path=extraction(self.server,corridor['positions'][i],dict(pickup_top_q=q,pickup_bottom=bottom,pickup_corridor=corridor),d)
                np.testing.assert_allclose(path.joint_trajectory.points[-1].positions,q,atol=1e-6)
                for state in sampled_positions(path):
                    pose=self.solver.evaluate(state)[0];np.testing.assert_allclose(pose[:2,3],reference[:2,3],atol=.0002);np.testing.assert_allclose(pose[:3,2],reference[:3,2],atol=.002)
            self.assertEqual(rt.read()['holders'][holder]['snapshots'],r['snapshots']);self.assertFalse(rt.read()['holders'][holder]['hardware_qualified'])
    def test_fixed_extraction_uses_stored_joint_branch_without_ik_search(self):
        from pinchy_motion import tool_payload
        for holder in self.owner['holders']:
            r=self.activate(holder);d=normalize_pickup(dict(holder=holder));top,bottom=poses(self.root,d)
            q=self.solver.search(top,r['snapshots']['top']['joint_radians'],'tool_axis',budget=.5,attempts=4,position_tolerance=1e-6,angle_tolerance=1e-5);corridor=prepare_corridor(self.server,q,d)
            context=tool_payload.begin('vertical_extract')
            try:
                with patch.object(self.solver,'search',side_effect=AssertionError('No new IK branch search for fixed extraction')):
                    path=extraction(self.server,corridor['positions'][-1],dict(pickup_top_q=q,pickup_bottom=bottom,pickup_corridor=corridor),d)
                np.testing.assert_allclose(path.joint_trajectory.points[-1].positions,q,atol=1e-6)
            finally:tool_payload.end(context)
    def test_holder_one_world_minus_half_mm_shift_preserves_height_and_vertical_line(self):
        r=self.activate('pen_hole_1');r['world_xy_offset_m']=[-.0005,0.];rt.save_holder('pen_hole_1',r)
        d=normalize_pickup(dict(holder='pen_hole_1'));top,bottom=poses(self.root,d);reference=rt.sample_pose(self.root,r['snapshots']['top'])
        self.assertAlmostEqual(top[0,3]-reference[0,3],-.0005);self.assertAlmostEqual(top[1,3],reference[1,3]);self.assertAlmostEqual(top[2,3]-reference[2,3],.020)
        np.testing.assert_allclose(top[:2,3],bottom[:2,3]);np.testing.assert_allclose(top[:3,:3],reference[:3,:3])
        q=self.solver.search(top,r['snapshots']['top']['joint_radians'],'tool_axis',budget=.5,attempts=4,position_tolerance=1e-6,angle_tolerance=1e-5);self.assertIsNotNone(q)
        self.assertLess(np.max(np.abs(np.asarray(q)-r['snapshots']['top']['joint_radians'])),.5)
        corridor=prepare_corridor(self.server,q,d);self.assertGreater(len(corridor['positions']),50)
        for offset in ([.051,0.],[float('nan'),0.],[True,0.],[0.]):
            invalid=copy.deepcopy(r);invalid['world_xy_offset_m']=offset
            if any(isinstance(v,float) and np.isnan(v) for v in offset):
                with patch.object(rt,'read',return_value=dict(holders=dict(pen_hole_1=invalid))):
                    with self.assertRaisesRegex(ValueError,'XY offset'):rt.active_record(self.root,'pen_hole_1')
            else:
                rt.save_holder('pen_hole_1',invalid)
                with self.assertRaisesRegex(ValueError,'XY offset'):rt.active_record(self.root,'pen_hole_1')
    def test_hover_and_vertical_branch_cache_reused_without_any_ik_search(self):
        from pinchy_motion.rack_transfer import rack_path
        self.server.hardware=False;r=self.activate('pen_hole_1');d=normalize_pickup(dict(holder='pen_hole_1'));top,bottom=poses(self.root,d);start=r['snapshots']['top']['joint_radians']
        rack_path(self.server,start,top,'pen_hole_1','approach',d)
        saved=self.server.rack_pose_cache['pen_hole_1/approach'];self.assertIn('insertion_corridor',saved)
        with patch.object(self.solver,'search',side_effect=AssertionError('Cached rack path must not solve IK')):
            rack_path(self.server,start,top,'pen_hole_1','approach',d)
            rack_path(self.server,start,top,'pen_hole_1','drop')
    def test_drop_equals_each_holders_pickup_approach_including_tuning(self):
        from pinchy_motion.pickup import drop_pose
        for holder in self.owner['holders']:
            r=self.activate(holder)
            if holder=='pen_hole_1':r['world_xy_offset_m']=[-.0005,0.];rt.save_holder(holder,r)
            expected=poses(self.root,normalize_pickup(dict(holder=holder)))[0]
            np.testing.assert_allclose(drop_pose(self.root,holder),expected,atol=1e-12)
    def test_old_five_mm_settings_cannot_bypass_twenty_mm_approach(self):
        r=self.activate('pen_hole_1');d=normalize_pickup(dict(holder='pen_hole_1'))
        d['clearance_m']-=.015;d['insertion_m']-=.015
        with self.assertRaisesRegex(ValueError,'20 mm above the saved TOP'):poses(self.root,d)
    def test_invalid_vertical_metadata_and_physical_qualification_not_bypassed(self):
        r=self.activate('pen_hole_1');r['vertical_span_m']+=.01;rt.save_holder('pen_hole_1',r)
        with self.assertRaisesRegex(ValueError,'span'):rt.active_record(self.root,'pen_hole_1')
        with self.assertRaisesRegex(ValueError,'Physical pickup'):qualified(ROOT/'calibration/pickup.json','unqualified',dict(),dict())
    def test_new_collision_still_rejects_vertical_corridor(self):
        r=self.activate('pen_hole_3');d=normalize_pickup(dict(holder='pen_hole_3'));top,bottom=poses(self.root,d);q=self.solver.search(top,r['snapshots']['top']['joint_radians'],'tool_axis',budget=.5,attempts=4,position_tolerance=1e-6,angle_tolerance=1e-5);corridor=prepare_corridor(self.server,q,d)
        def obstacle(*args):raise ValueError('new obstacle')
        self.server.validate_states=obstacle
        with self.assertRaisesRegex(ValueError,'new obstacle'):check_corridor(self.server,corridor,top,bottom)
if __name__=='__main__':unittest.main()
