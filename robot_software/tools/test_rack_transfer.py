#!/usr/bin/python3
"""Saved joint transfers: no IK on cache hits, actual rate/collision checks retained."""
import math,unittest,json,tempfile
from pathlib import Path
import xml.etree.ElementTree as ET
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import numpy as np
from pinchy_motion import rack_transfer as rt
from pinchy_motion.pickup_transit import joint_line,note_joint_validation
from pinchy_motion.geometry import segment_coefficients,extrema,seconds
from pinchy_bringup.control_contract import JOINTS

def fixture():
    def evaluate(q):
        t=np.eye(4);t[:3,:3]=np.diag([1.,-1.,-1.]);t[:3,3]=[q[0],0,q[1]];return t,None,None
    return NS(root=ET.Element('robot'),hardware=False,limits={n:dict(lower=-3.5,upper=3.5,velocity=math.radians(92.14),acceleration=math.radians(398.5)) for n in JOINTS},valid=Mock(),validate_states=Mock(),stop_requested=False,model_changed=False,ik_solver=NS(evaluate=evaluate,search=Mock(side_effect=AssertionError('unexpected IK'))))

class RackTransferTests(unittest.TestCase):
    def setUp(self):
        teaching=patch('pinchy_motion.rack_teaching.active_record',return_value=None);teaching.start();self.addCleanup(teaching.stop)

    def test_validation_proof_cannot_cross_request_or_model(self):
        s=NS(request_id='one',model='m',validation_digest=lambda p,scene:(p,scene),joint_validation_context=dict(request_id='one',model='m',scene='s',checked=set()))
        note_joint_validation(s,'first');self.assertIn(('first','s'),s.joint_validation_context['checked'])
        s.request_id='two';note_joint_validation(s,'second');self.assertNotIn(('second','s'),s.joint_validation_context['checked'])
        s.request_id='one';s.model='changed';note_joint_validation(s,'third');self.assertNotIn(('third','s'),s.joint_validation_context['checked'])
    def test_composed_validation_requires_every_original_part(self):
        s=NS(request_id='one',model='m',validation_digest=lambda p,scene:(p,scene),joint_validation_context=dict(request_id='one',model='m',scene='s',checked=set()))
        note_joint_validation(s,'a');note_joint_validation(s,'combined',['a','b']);self.assertNotIn(('combined','s'),s.joint_validation_context['checked'])
        note_joint_validation(s,'b');note_joint_validation(s,'combined',['a','b']);self.assertIn(('combined','s'),s.joint_validation_context['checked'])
    def test_actual_spline_rates_are_bounded_by_requested_60_180(self):
        s=fixture();path=joint_line(s,[0.]*6,[math.pi/2]*6);dt,c=segment_coefficients(*path.joint_trajectory.points)
        self.assertLess(dt,3.2)
        self.assertLessEqual(max(max(abs(v)) for v in extrema(c,dt,1)),math.radians(60.)+1e-9)
        self.assertLessEqual(max(max(abs(v)) for v in extrema(c,dt,2)),math.radians(180.)+1e-9)
    def test_saved_rack_endpoint_uses_no_ik_or_ompl(self):
        s=fixture();q=[.2,.3,0,0,0,0];target=s.ik_solver.evaluate(q)[0]
        with patch.object(rt,'defaults',return_value=dict(rack_joint_poses={'pen_hole_3/drop':dict(joint_deg=np.degrees(q).tolist(),**rt.cache_stamp(s))})):
            path,source=rt.rack_path(s,[.4,.2,0,0,0,0],target,'pen_hole_3','drop')
        self.assertIn('cached joint pose',source);s.ik_solver.search.assert_not_called();s.validate_states.assert_called_once()
    def test_cached_endpoint_does_not_bypass_new_collision(self):
        s=fixture();q=[.2,.3,0,0,0,0];target=s.ik_solver.evaluate(q)[0];s.validate_states.side_effect=ValueError('new obstacle')
        with patch.object(rt,'defaults',return_value=dict(rack_joint_poses={'pen_hole_3/drop':dict(joint_deg=np.degrees(q).tolist(),**rt.cache_stamp(s))})):
            with self.assertRaisesRegex(ValueError,'new obstacle'):rt.rack_path(s,[.4,.2,0,0,0,0],target,'pen_hole_3','drop')
        s.ik_solver.search.assert_not_called()
    def test_direct_clear_retreat_has_no_cartesian_or_endpoint_search(self):
        s=fixture();stage=[.2,.3,0,0,0,0]
        with patch.object(rt,'staging',return_value=(stage,s.ik_solver.evaluate(stage)[0])):
            path,source=rt.transfer_to_stage(s,[.4,.2,0,0,0,0],{})
        self.assertIn('direct',source);s.ik_solver.search.assert_not_called()
    def test_fallback_is_one_nearby_up_and_in_endpoint_not_a_full_trace(self):
        s=fixture();stage=[.2,.3,0,0,0,0];s.ik_solver.search=Mock(return_value=[.35,.46,0,0,0,0])
        with patch.object(rt,'staging',return_value=(stage,s.ik_solver.evaluate(stage)[0])),patch.object(rt,'defaults',return_value=dict(retreat_up_m=.06,retreat_in_m=.05)):
            path,source=rt.transfer_to_stage(s,[.4,.4,0,0,0,0],{})
        self.assertIn('up-and-in',source);s.ik_solver.search.assert_called_once();target=s.ik_solver.search.call_args.args[0];self.assertAlmostEqual(target[0,3],.35);self.assertAlmostEqual(target[2,3],.46)
    def test_cache_stamp_invalidates_changed_model_or_teaching(self):
        s=fixture();record=rt.cache_stamp(s);self.assertTrue(rt.cache_compatible(s,record))
        record['model_signature']='old';self.assertFalse(rt.cache_compatible(s,record))
        record=rt.cache_stamp(s)
        with patch('pinchy_motion.rack_teaching.revision',return_value='changed'):self.assertFalse(rt.cache_compatible(s,record))
    def test_persistent_endpoint_reused_after_server_restart_without_ik(self):
        s=fixture();s.hardware=True;q=[.2,.3,0,0,0,0];target=s.ik_solver.evaluate(q)[0]
        with tempfile.TemporaryDirectory() as folder,patch.object(rt,'ROOT',Path(folder)):
            path=Path(folder)/'calibration/pickup_transit.json';path.parent.mkdir();path.write_text(json.dumps(dict(rack_joint_poses={})))
            rt.remember(s,'pen_hole_1/approach',q,target)
            persisted=json.loads(path.read_text());fresh=fixture()
            with patch.object(rt,'defaults',return_value=persisted):rt.rack_path(fresh,[.4,.2,0,0,0,0],target,'pen_hole_1','drop')
            fresh.ik_solver.search.assert_not_called();fresh.validate_states.assert_called_once()
    def test_geometry_mismatch_does_not_trust_old_pose(self):
        s=fixture();self.assertFalse(rt.endpoint_matches(s,[.2,.3,0,0,0,0],s.ik_solver.evaluate([.3,.3,0,0,0,0])[0]))

if __name__=='__main__':unittest.main()
