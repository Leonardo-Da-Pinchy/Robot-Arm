#!/usr/bin/python3
"""Fine-jog teaching: bounded nudges, commanded-joint captures and saved records. No ROS graph or hardware."""
import copy,math,tempfile,time,unittest,xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch
import numpy as np
from pinchy_bringup.control_contract import JOINTS,model_limits
from pinchy_motion import fine_teach as ft,rack_teaching as rt,table_plane as table
from pinchy_motion.geometry import forward_kinematics

ROOT=Path(__file__).resolve().parents[1]
MODEL=(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text()


def snapshot(q):return dict(joint_radians=[float(v) for v in q])


class FineTeach(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root=ET.fromstring(MODEL);cls.limits=model_limits(cls.root)
        # Owner-taught vertical insertion for holder 2 (December 7), frozen here so the
        # test does not change when the live calibration is re-taught.
        cls.q=[-1.636758, -0.256175, -0.002638, 1.159689, -3.22903, 0.742447]
        cls.middle=[-1.634973, -0.254641, 0.213223, 1.087592, -3.232098, 0.516952]
        cls.bottom=[-1.633971, -0.256175, 0.280718, 1.013961, -3.230564, 0.516952]

    def test_nudges_are_small_single_joint_and_inside_limits(self):
        target=ft.jog_target(self.q,2,math.radians(.5),self.limits)
        self.assertEqual([i for i,(a,b) in enumerate(zip(self.q,target)) if a!=b],[2]);self.assertAlmostEqual(target[2]-self.q[2],math.radians(.5))
        for bad in (math.radians(6.01),0.,float('nan')):
            with self.assertRaises(ValueError):ft.jog_target(self.q,2,bad,self.limits)
        self.assertAlmostEqual(ft.MAX_STEP,math.radians(6.));self.assertAlmostEqual(ft.jog_target(self.q,2,-ft.MAX_STEP,self.limits)[2],self.q[2]-math.radians(6.))
        for bad in ():
            with self.assertRaises(ValueError):ft.jog_target(self.q,2,bad,self.limits)
        edge=list(self.q);edge[1]=self.limits[JOINTS[1]]['upper']-math.radians(.1)
        with self.assertRaisesRegex(ValueError,'limits'):ft.jog_target(edge,1,math.radians(.5),self.limits)
        self.assertAlmostEqual(ft.jog_target(edge,1,-math.radians(.5),self.limits)[1],edge[1]-math.radians(.5))
        with self.assertRaises(ValueError):ft.jog_target(self.q[:5],0,.01,self.limits)

    def test_goal_is_rest_to_rest_from_the_current_command_and_slow(self):
        target=ft.jog_target(self.q,0,-ft.MAX_STEP,self.limits);goal,seconds=ft.jog_goal(self.q,target,self.limits)
        first,last=goal.trajectory.points
        self.assertEqual(list(goal.trajectory.joint_names),JOINTS);self.assertEqual(list(first.positions),self.q);self.assertEqual(list(last.positions),target)
        for point in (first,last):self.assertFalse(any(point.velocities) or any(point.accelerations))
        self.assertGreaterEqual(seconds,.5);self.assertLessEqual(ft.MAX_STEP/seconds,ft.JOG_SPEED)
        self.assertAlmostEqual(last.time_from_start.sec+last.time_from_start.nanosec*1e-9,seconds,places=6)
        with self.assertRaises(ValueError):ft.jog_goal(self.q,[v+.11 for v in self.q],self.limits)

    def test_capture_saves_the_command_not_the_settled_measurement(self):
        now=100.;measured=[v-math.radians(.8) for v in self.q];rows=[(now-1+.05*i,measured) for i in range(20)]
        sample=ft.commanded_sample(self.q,rows,now,dict(safety='READY',force_sensor={}))
        self.assertEqual(sample['joint_radians'],self.q);np.testing.assert_allclose(sample['measured_joint_radians'],measured)
        np.testing.assert_allclose(sample['command_minus_measured_deg'],[.8]*6);self.assertEqual(sample['capture'],'powered_fine_jog_commanded')
        np.testing.assert_allclose(rt.sample_pose(self.root,sample),forward_kinematics(self.root,dict(zip(JOINTS,self.q)),'pointer_tip'))
        moving=[(now-1+.05*i,[v+i*math.radians(.05) for v in measured]) for i in range(20)]
        with self.assertRaisesRegex(ValueError,'moving'):ft.commanded_sample(self.q,moving,now)
        with self.assertRaisesRegex(ValueError,'fresh'):ft.commanded_sample(self.q,rows,now+2)

    def test_two_points_make_a_hover_three_mm_up_the_pen_line_and_a_vertical_descent(self):
        tip,hole=snapshot(self.q),snapshot(self.bottom);old=dict(model_signature=rt.signature(self.root),camera_mount_migration=dict(kept=True),world_xy_offset_m=[-.0005,0.],warnings_accepted=True)
        record=ft.line_record(self.root,old,tip,hole);line=record['fine_teach']
        upper,lower=ft.bore(self.root,tip),ft.bore(self.root,hole);direction=(upper-lower)/np.linalg.norm(upper-lower)
        np.testing.assert_allclose(ft.bore(self.root,record['snapshots']['top']),upper+.003*direction,atol=2e-6)
        base=rt.sample_pose(self.root,tip);hover=rt.sample_pose(self.root,record['snapshots']['top']);bottom=rt.sample_pose(self.root,record['snapshots']['bottom'])
        np.testing.assert_allclose(hover[:3,:3],base[:3,:3],atol=2e-5);np.testing.assert_allclose(bottom[:2,3],hover[:2,3],atol=2e-6)
        self.assertAlmostEqual(ft.bore(self.root,record['snapshots']['bottom'])[2],lower[2],places=5)
        self.assertEqual(record['approach_above_m'],0.);self.assertEqual(record['world_xy_offset_m'],[0.,0.]);self.assertEqual(record['planning_mode'],'top_vertical')
        self.assertEqual(record['camera_mount_migration'],dict(kept=True));self.assertNotIn('warnings_accepted',record);self.assertFalse(record['active'])
        self.assertEqual(line['pen_tip'],tip);self.assertEqual(line['hole'],hole);self.assertTrue(record['review']['record_usable'])
        self.assertAlmostEqual(line['sideways_at_hole_m'],float(np.linalg.norm((upper+.003*direction-lower)[:2])))
        with tempfile.TemporaryDirectory() as folder,patch.object(rt,'PATH',Path(folder)/'rack.json'):
            record.update(active=True,warnings_accepted=True);rt.save_holder('pen_hole_2',record)
            from pinchy_motion.pickup import poses,normalize_pickup
            top,low=poses(self.root,normalize_pickup(dict(holder='pen_hole_2')))
            np.testing.assert_allclose(top[:3,3],hover[:3,3],atol=1e-9);np.testing.assert_allclose(low[:3,3],bottom[:3,3],atol=1e-8)

    def test_deep_hole_point_still_defines_the_line_but_descent_is_capped(self):
        tip,hole=snapshot(self.q),snapshot(self.bottom);upper,lower=ft.bore(self.root,tip),ft.bore(self.root,hole)
        with patch.object(ft,'MAX_DESCENT',.02):record=ft.line_record(self.root,None,tip,hole)
        line=record['fine_teach'];self.assertTrue(line['descent_capped']);self.assertAlmostEqual(record['vertical_span_m'],.02,places=5)
        self.assertGreater(line['hole_below_hover_m'],.02);np.testing.assert_allclose(ft.bore(self.root,record['snapshots']['top']),upper+.003*(upper-lower)/np.linalg.norm(upper-lower),atol=2e-6)
        self.assertLessEqual(ft.MAX_DESCENT,.10)
        old=dict(model_signature=rt.signature(self.root),snapshots=dict(bottom=snapshot(self.middle)))
        kept=ft.line_record(self.root,old,tip,hole);floor=rt.sample_pose(self.root,snapshot(self.middle))[2,3]
        self.assertAlmostEqual(rt.sample_pose(self.root,kept['snapshots']['bottom'])[2,3],floor,places=5);self.assertTrue(kept['fine_teach']['descent_capped'])
        again=ft.line_record(self.root,kept,tip,hole);self.assertAlmostEqual(again['vertical_span_m'],kept['vertical_span_m'],places=5)

    def test_swapped_close_or_leaning_points_are_refused(self):
        tip,hole=snapshot(self.q),snapshot(self.bottom)
        with self.assertRaisesRegex(ValueError,'swapped'):ft.line_record(self.root,None,hole,tip)
        with self.assertRaisesRegex(ValueError,'apart'):ft.line_record(self.root,None,tip,tip)
        fresh=ft.line_record(self.root,dict(model_signature='other',camera_mount_migration=1),tip,hole)
        self.assertNotIn('camera_mount_migration',fresh);self.assertEqual(fresh['source'],'powered_fine_jog_two_point_line')

    def test_table_contacts_from_commands_fit_and_validate(self):
        contact=dict(ft.TABLE_CONTACT,verified=True);samples=[]
        for pan,lift in [(-.4,0.),(0.,.1),(.4,0.),(.2,.2),(-.2,.2)]:
            q=list(self.q);q[0]+=pan;q[1]+=lift;sample=ft.table_sample(self.root,q,contact,1)
            # Flatten onto one plane: this checks the record format, not arm geometry.
            sample['xyz_m'][2]=-.005;sample['normal_into_table']=[0.,0.,-1.];samples.append(sample)
        self.assertEqual(list(samples[0]['joint_positions_rad']),JOINTS)
        document=table.profile(MODEL,contact,samples,.006,'base_parallel','workspace_floor');table.validate(copy.deepcopy(document),MODEL)
        self.assertAlmostEqual(document['fit']['center_m'][2],-.005)
        expected=forward_kinematics(self.root,dict(zip(JOINTS,self.q)),tip='pen_holder_link')
        np.testing.assert_allclose(ft.table_sample(self.root,self.q,contact,1)['xyz_m'],expected[:3,3]+expected[:3,:3]@np.array(contact['xyz_m']))


if __name__=='__main__':unittest.main()
