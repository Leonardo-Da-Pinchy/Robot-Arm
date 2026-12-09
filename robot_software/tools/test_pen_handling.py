#!/usr/bin/python3
"""Stepwise handling state/order and drop semantics. All clients fake; no hardware."""
import copy,unittest,math
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import numpy as np
from pinchy_motion import pen_handling as ph
from pinchy_motion.pickup import normalize_pickup

def spec(action='pickup',held=0,target=3):return dict(session_id='test',index=0,action=action,declared_held=held,target_holder='pen_hole_'+str(target),drop_height_m=.03,settings=normalize_pickup(dict(use_staging=True,require_contact=True,calibration_cycles=2,post_grip_check=True)))
def server():
    s=NS(model='model',hardware=False,pen_handling_session=None,pen_inventory=dict(held=None,source='startup_unknown'),get_logger=lambda:Mock())
    s.ik_solver=NS(evaluate=lambda q:(np.eye(4),None,None));return s

class HandlingStateTests(unittest.TestCase):
    def test_return_is_air_drop_into_held_slot_with_no_seating_or_grip(self):
        rows=ph.sequence(spec('return',held=2,target=1));kinds=[r['kind'] for r in rows]
        self.assertNotIn('touch',kinds);self.assertNotIn('grip',kinds);self.assertNotIn('preinsert',kinds)
        self.assertLess(kinds.index('return_hover'),kinds.index('drop'));self.assertLess(kinds.index('confirm_drop'),len(kinds)-1);self.assertEqual(kinds[-1],'stage')
        self.assertTrue(all(r['holder']=='pen_hole_2' for r in rows[1:]));self.assertEqual(rows[kinds.index('confirm_drop')]['value'],0)
    def test_change_returns_old_before_pickup_and_same_marker_is_no_change(self):
        rows=ph.sequence(spec('change',held=1,target=3));kinds=[r['kind'] for r in rows];self.assertLess(kinds.index('confirm_drop'),kinds.index('pickup_approach'))
        # Single-touch pickup backs off the sensor before gripping, so the grip traps no load.
        basic=dict(spec('pickup',held=0,target=2));basic['settings']=normalize_pickup(dict(use_staging=True,require_contact=True,calibration_cycles=1,post_grip_check=False))
        kinds=[r['kind'] for r in ph.sequence(basic)];touch=kinds.index('touch');self.assertEqual(kinds[touch:touch+3],['touch','unload','grip']);self.assertEqual(kinds.count('unload'),1)
        self.assertEqual([r['kind'] for r in ph.sequence(spec('change',held=3,target=3))],['confirm_inventory'])
    def test_unknown_inventory_invalid_drop_and_contact_bypass_reject(self):
        for change in [dict(declared_held=-1),dict(drop_height_m=0),dict(drop_height_m=.08),dict(action='return',declared_held=0),dict(action='pickup',declared_held=2)]:
            with self.subTest(change=change):
                with self.assertRaises(ValueError):ph.sequence(dict(spec(),**change))
        d=spec();d['settings'].update(stop_on_contact=False,require_contact=False,calibration_cycles=0)
        with self.assertRaises(ValueError):ph.normalize(d)
    def test_planning_confirmation_does_not_change_inventory_or_advance(self):
        s=server();op,path,errors,meta,description=ph.compile_step(s,spec(),[0.]*6)
        self.assertEqual(op['kind'],'pen_state_confirmation');self.assertIsNone(s.pen_inventory['held']);self.assertEqual(s.pen_handling_session['index'],0)
        ph.commit(s,dict(pen_handling=meta));self.assertEqual(s.pen_inventory['held'],0);self.assertEqual(s.pen_handling_session['index'],1)
        with self.assertRaises(RuntimeError):ph.validate_execution_order_only(s,meta)
    def test_physical_inventory_confirmation_does_not_require_contact_qualification(self):
        s=server();s.hardware=True;s.force_snapshot=Mock(side_effect=AssertionError('confirmation is not a force probe'))
        op,path,errors,meta,_=ph.compile_step(s,spec(),[0.]*6);self.assertFalse(errors);self.assertEqual(op['kind'],'pen_state_confirmation');s.force_snapshot.assert_not_called()
    def test_unqualified_attended_contact_is_executable_but_sensor_faults_still_block(self):
        s=server();s.hardware=True;s.force_snapshot=Mock(return_value=dict(valid=True,state='no_contact'));s.get_parameter=lambda name:NS(value='unqualified.json')
        with patch.object(ph,'qualified',side_effect=ValueError('Not qualified')):
            self.assertEqual(ph.attended_contact_status(s,{}),'Not qualified')
            s.force_snapshot.return_value=dict(valid=True,state='overload')
            with self.assertRaisesRegex(RuntimeError,'overload'):ph.attended_contact_status(s,{})
            s.force_snapshot.return_value=dict(valid=False,state='invalid')
            with self.assertRaisesRegex(RuntimeError,'Fresh valid'):ph.attended_contact_status(s,{})
            s.force_snapshot.side_effect=RuntimeError('stale sensor')
            with self.assertRaisesRegex(RuntimeError,'stale sensor'):ph.attended_contact_status(s,{})
    def test_physical_touch_preview_and_execution_ignore_only_qualification_gate(self):
        from pinchy_motion.job_planning import stationary
        s=server();s.hardware=True;s.force_snapshot=Mock(return_value=dict(valid=True,state='no_contact'));s.get_parameter=lambda name:NS(value='unqualified.json')
        settings=normalize_pickup(dict(holder='pen_hole_1',require_contact=True,calibration_cycles=1));d=dict(spec(),settings=dict(settings,use_staging=True));_,session,rows,_=ph.session_for(s,d)
        index=next(i for i,row in enumerate(rows) if row['kind']=='touch');session['index']=index
        top=np.eye(4);top[:3,:3]=np.diag([1.,-1.,-1.]);top[2,3]=.1;bottom=top.copy();bottom[2,3]=.04
        session['anchors'].update(pickup_top=top,pickup_bottom=bottom,pickup_corridor={})
        s.ik_solver.evaluate=lambda q:(top,None,None)
        from pinchy_motion import rack_insertion
        with patch.object(ph,'qualified',side_effect=ValueError('Not qualified')),patch.object(rack_insertion,'axial_path',return_value=stationary([0.]*6,.1)):
            op,path,errors,meta,_=ph.compile_step(s,dict(d,index=index),[0.]*6)
            self.assertFalse(errors);self.assertTrue(op['force_stop']);self.assertTrue(op['require_contact']);self.assertEqual(meta['contact_calibration_note'],'Not qualified')
            ph.validate_execution(s,dict(pen_handling=meta))
            from pinchy_motion.server import MotionServer
            from rclpy.action import GoalResponse
            import threading
            s.plans={'preview':dict(pen_handling=meta,pickup_qualification_pending=bool(errors),target_revision=0)};s.active=False;s.stopping=False;s.operation=threading.Lock();s.target_editor=NS(revision=0)
            self.assertEqual(MotionServer.goal(s,NS(plan_id='preview',hardware_confirmed=True)),GoalResponse.ACCEPT)
    def test_grip_is_servo_only_and_loaded_check_is_deferred_to_extract(self):
        from pinchy_motion import tool_payload
        s=server();s.pen_inventory=dict(held=0);s.grabber_snapshot=lambda **kw:dict(grab_configured=True,release_configured=True,grab_pwm_seconds=1.)
        d=spec();_,session,rows,_=ph.session_for(s,d);index=next(i for i,row in enumerate(rows) if row['kind']=='grip');session['index']=index
        with patch.object(ph,'extraction',side_effect=AssertionError('Servo step must not plan arm extraction')):
            op,path,errors,meta,_=ph.compile_step(s,dict(d,index=index),[0.]*6)
        self.assertEqual(op['command'],'grab');self.assertEqual(op['kind'],'grabber');self.assertFalse(errors)
        self.assertTrue(all(list(point.positions)==[0.]*6 for point in path.joint_trajectory.points))
        self.assertEqual(tool_payload.handling_mode(s,dict(d,index=index)),'empty')
        session['index']=next(i for i,row in enumerate(rows) if row['kind']=='extract')
        with patch.object(tool_payload,'vertical_extraction_ignores_pen',return_value=False):self.assertEqual(tool_payload.handling_mode(s,dict(d,index=session['index'])),'loaded')
        with patch.object(tool_payload,'vertical_extraction_ignores_pen',return_value=True):self.assertEqual(tool_payload.handling_mode(s,dict(d,index=session['index'])),'vertical_extract')
    def test_normal_pickup_speed_doubled_without_speeding_up_probe(self):
        d=normalize_pickup({});self.assertEqual(d['speed_m_s'],.004);self.assertEqual(d['probe_speed_m_s'],.0005)
        with self.assertRaises(ValueError):normalize_pickup(dict(speed_m_s=.0041))
    def test_cannot_plan_out_of_order_or_change_settings_mid_session(self):
        s=server();ph.session_for(s,spec())
        with self.assertRaises(ValueError):ph.session_for(s,dict(spec(),index=2))
        with self.assertRaises(ValueError):ph.session_for(s,dict(spec(),drop_height_m=.04))
    def test_interrupted_drop_is_unknown_and_cannot_advance(self):
        s=server();ph.session_for(s,spec('return',held=3));s.pen_inventory=dict(held=3)
        ph.failed(s,dict(pen_handling=dict(kind='drop')));self.assertIsNone(s.pen_inventory['held']);self.assertTrue(s.pen_handling_session['invalid'])
    def test_drop_checks_measured_hover_before_releasing(self):
        s=server();hover=np.eye(4);ph.check_drop_pose(s,[0.]*6,dict(return_hover=hover))
        hover[2,3]=.01
        with self.assertRaisesRegex(ValueError,'not at'):ph.check_drop_pose(s,[0.]*6,dict(return_hover=hover))
    def test_external_servo_commands_invalidate_inventory_but_owned_command_and_auto_off_do_not(self):
        s=server();ph.session_for(s,spec());s.pen_inventory=dict(held=3)
        ph.observe_grabber(s,dict(server_session_id='servo',command_sequence=2))
        s.grabber_snapshot=lambda **k:dict(server_session_id='servo',command_sequence=2);ph.expect_grabber(s)
        ph.observe_grabber(s,dict(server_session_id='servo',command_sequence=3));self.assertEqual(s.pen_inventory['held'],3)
        ph.observe_grabber(s,dict(server_session_id='servo',command_sequence=3,pwm_enabled=False));self.assertEqual(s.pen_inventory['held'],3)
        ph.observe_grabber(s,dict(server_session_id='servo',command_sequence=4));self.assertIsNone(s.pen_inventory['held']);self.assertTrue(s.pen_handling_session['invalid'])
    def test_first_transfer_does_not_plan_future_rack_or_insertion(self):
        from pinchy_motion.job_planning import stationary
        s=server();s.validate_states=Mock();s.stop_requested=False;s.model_changed=False;d=spec();ph.session_for(s,d);s.pen_handling_session['index']=1;d['index']=1
        with patch('pinchy_motion.rack_transfer.transfer_to_stage',return_value=(stationary([0.]*6,.1),'saved transfer')) as transfer,patch.object(ph,'cartesian',side_effect=AssertionError('no dense Cartesian transfer')):
            ph.compile_step(s,d,[0.]*6)
        transfer.assert_called_once()
    def test_contact_history_uses_acknowledged_event_not_later_stale_snapshot(self):
        from pinchy_motion.job_planning import stationary
        s=server();s.force_snapshot=Mock(side_effect=AssertionError('do not reread historical contact'));ph.session_for(s,spec());s.pen_handling_session.update(index=4,contacts=[],anchors={'pickup_bottom':np.eye(4)})
        meta=dict(session_id='test',digest=s.pen_handling_session['digest'],index=4,kind='touch',update={},settings=normalize_pickup({}))
        record=dict(pen_handling=meta,operations=[dict(trajectory=stationary([0.]*6,.1))],pen_sensor_event=dict(contact=True,held=[0.]*6,sensor_sample=dict(valid=True,voltage_v=3.1,sequence=77)))
        ph.commit(s,record);self.assertEqual(s.pen_handling_session['contacts'][0]['sensor_sequence'],77);s.force_snapshot.assert_not_called()
    def test_missing_contact_event_cannot_advance_touch(self):
        from pinchy_motion.job_planning import stationary
        s=server();ph.session_for(s,spec());s.pen_handling_session.update(index=4,contacts=[],anchors={'pickup_bottom':np.eye(4)})
        meta=dict(session_id='test',digest=s.pen_handling_session['digest'],index=4,kind='touch',update={},settings=normalize_pickup({}))
        with self.assertRaisesRegex(RuntimeError,'No acknowledged contact'):ph.commit(s,dict(pen_handling=meta,operations=[dict(trajectory=stationary([0.]*6,.1))]))
        self.assertEqual(s.pen_handling_session['index'],4)
    def test_extraction_keeps_exact_approach_joints_despite_pose_ik_redundancy(self):
        from pinchy_bringup.control_contract import JOINTS
        s=server();s.limits={n:dict(lower=-2.,upper=2.,velocity=1.,acceleration=3.) for n in JOINTS};s.valid=Mock();s.validate_states=Mock();s.stop_requested=False;s.model_changed=False
        def evaluate(q):
            t=np.eye(4);t[:3,:3]=np.diag([1.,-1.,-1.]);t[2,3]=q[0];j=np.zeros((3,6));j[2,0]=1.;return t,j,np.zeros((3,6))
        def search(target,seed,*args,**kwargs):q=list(seed);q[0]=target[2,3];q[1]+=.01;return q
        s.ik_solver=NS(evaluate=evaluate,search=search);start=[.05,.2,0,0,0,0];end=[.06,0,0,0,0,0];anchors=dict(pickup_top_q=end,pickup_bottom=evaluate(start)[0]);settings=normalize_pickup(dict(insertion_m=.02))
        path=ph.extraction(s,start,anchors,settings)
        np.testing.assert_allclose(path.joint_trajectory.points[0].positions,start,atol=1e-12);np.testing.assert_allclose(path.joint_trajectory.points[-1].positions,end,atol=1e-12);s.validate_states.assert_called_once()

if __name__=='__main__':unittest.main()
