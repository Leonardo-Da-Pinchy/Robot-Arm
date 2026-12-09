#!/usr/bin/env python3
"""Joint-zero calibration from table-grid touches: recovery of planted errors, gates, and the save."""
import copy,json,math,shutil,sys,tempfile,unittest
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/pinchy_motion'))
from pinchy_motion import workspace_calibration as wc
from pinchy_motion import table_plane as tp
from pinchy_motion.ik import BoundedIK
from pinchy_bringup.control_contract import JOINTS,model_limits

TRUE_ZERO_DEG=np.array([1.0,-0.8,1.2,-0.6,0.9,-1.1])
TRUE_PEN_M=.002
TABLE_Z=-.0145


def description():
    """The robot description as the hardware launch builds it from arm.json (limits + zero params)."""
    root=ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot();profile=json.loads((ROOT/'calibration/arm.json').read_text())
    control=ET.SubElement(root,'ros2_control',name='arm',type='system')
    for name in JOINTS:
        j=profile['joints'][name];limit=root.find(f"joint[@name='{name}']/limit");limit.set('lower',str(j['min_radians']));limit.set('upper',str(j['max_radians']))
        joint=ET.SubElement(control,'joint',name=name)
        for key in ('servo_id','zero_tick','direction','min_tick','max_tick','min_radians','max_radians'):ET.SubElement(joint,'param',name=key).text=str(j[key])
    return ET.tostring(root,encoding='unicode'),profile


def synthetic_touches(root,extra_postures=True,noise_m=0.,seed=1):
    """Commanded angles a calibrated arm would report with its pen tip on each grid point."""
    solver=BoundedIK(root,model_limits(root));rng=np.random.default_rng(seed);delta=np.radians(TRUE_ZERO_DEG);touches=[]
    def touch(row,col,tilt_deg,roll_deg):
        goal=wc.grid_point(row,col,TABLE_Z)+rng.normal(0,noise_m,3);q=np.zeros(6)
        for _ in range(3):  # the true tip is the pointer tip plus the pen length error along the pen
            T=np.eye(4);R=np.diag([1.,-1.,-1.])
            from scipy.spatial.transform import Rotation
            R=Rotation.from_euler('z',roll_deg,degrees=True).as_matrix()@Rotation.from_euler('y',tilt_deg,degrees=True).as_matrix()@R
            T[:3,:3]=R;axis=R[:,2];T[:3,3]=goal-TRUE_PEN_M*axis
            found=solver.search(T,q,'tool_axis' if tilt_deg==0 and row<=3 else 'position',budget=2.)
            if found is None:return
            q=np.asarray(found);axis=solver.evaluate(q)[0][:3,2]
            T[:3,3]=goal-TRUE_PEN_M*axis
            found=solver.search(T,q,'position',budget=2.)
            if found is None:return
            q=np.asarray(found)
        touches.append(dict(point=wc.label(row,col),commanded_rad=(q-delta).tolist()))
    for row in range(1,6):
        for col in range(1,6):touch(row,col,0.,0.)
    if extra_postures:
        # The re-touches the tool asks for: pen leaning toward / away from the robot and to the sides.
        for (row,col),tilt,roll in (((1,2),40,0),((1,4),40,180),((2,3),40,0),((2,3),40,180),((3,2),35,0),((3,4),35,180),((2,2),30,90),((2,4),30,-90)):touch(row,col,tilt,roll)
    return touches


class Calibration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.xml,cls.profile=description();cls.root=ET.fromstring(cls.xml)
        cls.touches=synthetic_touches(cls.root)

    def test_grid_reference(self):
        self.assertAlmostEqual(wc.GRID_FIRST_ROW_X_M,-.0271646+.127,places=6)
        self.assertTrue(np.allclose(wc.grid_point(5,1),[wc.GRID_FIRST_ROW_X_M+.4,-.2,0]))
        self.assertEqual(wc.parse_label('r2c3'),(2,3));self.assertEqual(wc.parse_label('45'),(4,5))
        with self.assertRaises(ValueError):wc.parse_label('77')

    def test_recovers_planted_zero_errors_and_passes_gates(self):
        self.assertGreaterEqual(len(self.touches),28)
        report=wc.evaluate(self.root,self.touches,self.profile,TABLE_Z+.003)
        found=np.array([report['correction_deg'][n] for n in JOINTS])
        self.assertTrue(np.all(np.abs(found-TRUE_ZERO_DEG)<=.06),f'{found} vs {TRUE_ZERO_DEG}')   # within tick rounding
        self.assertAlmostEqual(report['pen_length_m'],TRUE_PEN_M,delta=3e-4);self.assertAlmostEqual(report['table_z_m'],TABLE_Z,delta=3e-4)
        self.assertLess(report['rms_m'],.0005);self.assertGreater(report['before_rms_m'],.004)
        self.assertTrue(report['ok'],report['problems'])

    def test_noisy_touches_still_recover_within_a_fraction_of_a_degree(self):
        touches=synthetic_touches(self.root,noise_m=.0005,seed=4)
        report=wc.evaluate(self.root,touches,self.profile,TABLE_Z)
        found=np.array([report['correction_deg'][n] for n in JOINTS])
        self.assertTrue(np.all(np.abs(found-TRUE_ZERO_DEG)<.3),found);self.assertTrue(report['ok'],report['problems'])

    def test_gates_refuse_poor_data(self):
        few=wc.evaluate(self.root,self.touches[:12],self.profile,TABLE_Z)
        self.assertFalse(few['ok']);self.assertTrue(any('touches' in p for p in few['problems']))
        bad=copy.deepcopy(self.touches);bad[7]['point']='R2C4'   # touched the wrong point
        report=wc.evaluate(self.root,bad,self.profile,TABLE_Z)
        self.assertFalse(report['ok']);self.assertTrue(any('R2C4' in p or 'fit error' in p for p in report['problems']),report['problems'])

    def test_save_writes_zeros_converts_taught_points_and_keeps_backups(self):
        folder=Path(tempfile.mkdtemp())/'robot';(folder/'calibration').mkdir(parents=True)
        shutil.copytree(ROOT/'tools',folder/'tools',ignore=shutil.ignore_patterns('__pycache__'));(folder/'src/pinchy_description/urdf').mkdir(parents=True)
        shutil.copy(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf',folder/'src/pinchy_description/urdf/');shutil.copytree(ROOT/'src/pinchy_description/config',folder/'src/pinchy_description/config')
        cal=folder/'calibration';sig=tp.model_signature(self.xml)
        for name in ('arm.json','rack_teaching.json','table_plane.json'):shutil.copy(ROOT/'calibration'/name,cal/name)
        rack=json.loads((cal/'rack_teaching.json').read_text())
        for h in rack['holders'].values():h['model_signature']=sig
        (cal/'rack_teaching.json').write_text(json.dumps(rack))
        table=json.loads((cal/'table_plane.json').read_text());table['model_signature']=sig;(cal/'table_plane.json').write_text(json.dumps(table))
        report=wc.evaluate(self.root,self.touches,self.profile,TABLE_Z)
        summary=wc.apply(self.xml,report,self.touches,cal)
        arm=json.loads((cal/'arm.json').read_text())
        for i,name in enumerate(JOINTS):
            j,old=arm['joints'][name],self.profile['joints'][name]
            self.assertEqual(j['zero_tick'],report['zero_ticks'][name]);self.assertEqual((j['min_tick'],j['max_tick']),(old['min_tick'],old['max_tick']))
            # Same physical tick, new angle = old angle + correction.
            expected=old['direction']*(old['zero_tick']-j['zero_tick'])*wc.TICK
            self.assertAlmostEqual(expected,report['params'][i],places=12)
        self.assertEqual(len(arm['workspace_zero_calibrations']),1)
        self.assertEqual(len(list((cal/'backups').glob('*-before-workspace-zero-*.json'))),3)
        # Taught rack poses and the table keep their physical joint ticks and match the new model.
        new_xml=wc.new_description(self.xml,self.profile,arm);new_sig=tp.model_signature(new_xml)
        rack2=json.loads((cal/'rack_teaching.json').read_text());table2=json.loads((cal/'table_plane.json').read_text())
        self.assertTrue(all(h['model_signature']==new_sig for h in rack2['holders'].values()));self.assertEqual(table2['model_signature'],new_sig)
        before=rack['holders']['pen_hole_1']['snapshots']['top']['joint_radians'];after=rack2['holders']['pen_hole_1']['snapshots']['top']['joint_radians']
        self.assertTrue(np.allclose(np.subtract(after,before),report['params'][:6]))
        tp.validate(table2,new_xml)   # the converted plane is consistent with its samples
        wc.check_with_startup(folder,arm)
        self.assertIn('converted',summary['table'])


if __name__=='__main__':unittest.main()
