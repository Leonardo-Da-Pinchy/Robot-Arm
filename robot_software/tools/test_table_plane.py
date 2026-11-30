#!/usr/bin/python3
"""Plane fit, metadata, explicit UI capture and scene activation on mocks only."""
import copy,json,math,os,tempfile,time,unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from pinchy_motion import table_plane
from pinchy_motion.table_plane_panel import TablePlaneDialog
from pinchy_motion.geometry import forward_kinematics
from test_cartesian import CartesianFixture,ROOT,JOINTS


def contacts():
    n=np.array([-.03,.02,1.]);n/=np.linalg.norm(n);rows=[]
    for x,y in [(.55,-.1),(.75,-.1),(.55,.1),(.75,.1),(.65,0.),(.70,.05)]:
        z=.03*x-.02*y-.02
        rows.append(dict(xyz_m=[x,y,z],normal_into_table=(-n).tolist(),joint_positions_rad=dict.fromkeys(JOINTS,0.),timestamp_ns=1))
    return rows


def contact():return dict(frame='pen_holder_link',xyz_m=[0.,-.087,.0188],verified=True,normal=[0.,-1.,0.])


class PlaneMath(unittest.TestCase):
    def setUp(self):self.model=(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text()
    def test_tilted_plane_fit_and_consistent_patch(self):
        fit=table_plane.fit(contacts());self.assertLess(fit['rms_m'],1e-12)
        n=np.array(fit['normal']);self.assertGreater(n[2],.99)
        for s in contacts():self.assertAlmostEqual(n@np.array(s['xyz_m'])+fit['offset_m'],0.,places=12)
        self.assertAlmostEqual(n@np.array(fit['center_m'])+fit['offset_m'],0.,places=12)
        np.testing.assert_allclose(np.array(fit['rotation'])[:,2],n,atol=1e-12)
    def test_horizontal_mean_preserves_raw_contacts_and_reports_scatter(self):
        rows=contacts();original=copy.deepcopy(rows)
        data=table_plane.profile(self.model,contact(),rows,.006,'base_parallel','workspace_floor')
        f=data['fit'];z=np.array([p['xyz_m'][2] for p in rows])
        self.assertEqual(rows,original);self.assertEqual(data['samples'],original)
        self.assertEqual(f['normal'],[0.,0.,1.]);np.testing.assert_allclose(f['rotation'],np.eye(3))
        self.assertAlmostEqual(f['center_m'][2],z.mean());self.assertAlmostEqual(f['offset_m'],-z.mean())
        self.assertAlmostEqual(f['rms_m'],z.std());self.assertAlmostEqual(f['max_error_m'],max(abs(z-z.mean())))
        self.assertGreater(f['unconstrained_tilt_deg'],1.)
        self.assertEqual(table_plane.validate(data,self.model),data)
        with self.assertRaises(ValueError):table_plane.profile(self.model,contact(),rows,.002,'base_parallel')
        wrong=copy.deepcopy(data);wrong['fit_mode']='free'
        with self.assertRaises(ValueError):table_plane.validate(wrong,self.model)
        with self.assertRaises(ValueError):table_plane.fit(rows,.006,'unknown')
    def test_workspace_floor_replacement_and_legacy_patch(self):
        from pinchy_motion.scene_geometry import table_collision_updates,scene_objects
        from moveit_msgs.msg import CollisionObject
        definition=dict(objects=[dict(id='example_floor',frame='base_link',size=[1.2,1.2,.04],center=[0.,0.,-.04]),dict(id='fixture',frame='base_link',size=[.1,.1,.1],center=[.4,0.,.1])])
        data=table_plane.profile(self.model,contact(),contacts(),.006,'base_parallel','workspace_floor')
        updates=table_collision_updates(data,definition)
        self.assertEqual([(o.id,o.operation) for o in updates],[('example_floor',CollisionObject.REMOVE),('calibrated_table_patch',CollisionObject.ADD)])
        box=updates[1];self.assertEqual(list(box.primitives[0].dimensions),[1.2,1.2,.04])
        pose=box.primitive_poses[0];self.assertEqual(pose.position.x,0.);self.assertEqual(pose.position.y,0.)
        self.assertAlmostEqual(pose.position.z+.02,-data['fit']['offset_m']);self.assertEqual(pose.orientation.w,1.)
        self.assertEqual(scene_objects(definition)[1].id,'fixture')
        legacy=table_plane.profile(self.model,contact(),contacts());legacy.pop('fit_mode');legacy.pop('scene_role')
        table_plane.validate(legacy,self.model)
        self.assertEqual(len(table_collision_updates(legacy,definition)),1)
        self.assertEqual(table_collision_updates(legacy,definition)[0].primitives[0].dimensions[2],.03)
    def test_bad_contacts_and_stale_geometry_reject(self):
        for rows in [contacts()[:2],[dict(xyz_m=[x,0.,0.]) for x in [.1,.2,.3]],contacts()+[dict(xyz_m=[.6,0.,.2])]]:
            with self.assertRaises(ValueError):table_plane.fit(rows)
        rows=contacts();rows[0]['normal_into_table']=[0.,0.,1.]
        with self.assertRaises(ValueError):table_plane.fit(rows)
        with self.assertRaises(ValueError):table_plane.profile(self.model,dict(contact(),verified=False),contacts())
        data=table_plane.profile(self.model,contact(),contacts());wrong=copy.deepcopy(data);wrong['model_signature']='old'
        with self.assertRaises(ValueError):table_plane.validate(wrong,self.model)
        wrong=copy.deepcopy(data);wrong['fit']['offset_m']+=.01
        with self.assertRaises(ValueError):table_plane.validate(wrong,self.model)
    def test_atomic_roundtrip_and_separate_mock_path(self):
        data=table_plane.profile(self.model,contact(),contacts())
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'plane.json';table_plane.save(p,data);table_plane.save(p,data)
            self.assertTrue(p.with_suffix('.json.bak').exists());self.assertEqual(table_plane.validate(json.loads(p.read_text()),self.model),data)
        self.assertNotEqual(table_plane.default_path(True),table_plane.default_path(False))
    def test_signature_ignores_turn_branch_but_detects_physical_zero_change(self):
        import xml.etree.ElementTree as ET
        root=ET.fromstring(self.model);control=ET.SubElement(root,'ros2_control');joint=ET.SubElement(control,'joint',name='wrist_roll')
        zero=ET.SubElement(joint,'param',name='zero_tick');zero.text='1748';ET.SubElement(joint,'param',name='direction').text='1'
        signature=table_plane.model_signature(ET.tostring(root,encoding='unicode'))
        zero.text='5844';self.assertEqual(signature,table_plane.model_signature(ET.tostring(root,encoding='unicode')))
        zero.text='1749';self.assertNotEqual(signature,table_plane.model_signature(ET.tostring(root,encoding='unicode')))


class PlaneSystem(CartesianFixture,unittest.TestCase):
    hardware=False
    @classmethod
    def setUpClass(cls):
        cls.profile_folder=tempfile.TemporaryDirectory();cls.old_path=os.environ.get('PINCHY_TABLE_PLANE_CONFIG');os.environ['PINCHY_TABLE_PLANE_CONFIG']=str(Path(cls.profile_folder.name)/'table.json')
        super().setUpClass()
    @classmethod
    def tearDownClass(cls):
        super().tearDownClass()
        if cls.old_path is None:os.environ.pop('PINCHY_TABLE_PLANE_CONFIG',None)
        else:os.environ['PINCHY_TABLE_PLANE_CONFIG']=cls.old_path
        cls.profile_folder.cleanup()
    def test_on_demand_capture_fit_save_load_and_shared_scene_activation(self):
        from python_qt_binding.QtWidgets import QApplication
        from pinchy_motion.panel import PosePanel
        from pinchy_jobs.panel import JobPanel
        from std_srvs.srv import Trigger
        from pinchy_motion_interfaces.action import ExecutePlan
        from moveit_msgs.srv import GetPlanningScene
        from moveit_msgs.msg import PlanningSceneComponents
        app=QApplication.instance() or QApplication([]);nodes=[];windows=[];dialog=None
        def until(predicate,seconds=10):
            deadline=time.monotonic()+seconds
            while not predicate() and time.monotonic()<deadline:app.processEvents();self.pump(.02)
            self.assertTrue(predicate(),dialog.quality.text() if dialog else 'waiting')
        try:
            for kind in [PosePanel,JobPanel]:
                node=self.node.__class__('plane_'+kind.__name__,context=self.context);nodes.append(node);window=kind(node);windows.append(window)
                self.assertFalse(hasattr(window,'table_plane_dialog'))
            windows[0].open_table_plane();dialog=windows[0].table_plane_dialog
            until(lambda:dialog.model is not None and dialog.stationary())
            self.assertTrue(dialog.horizontal.isChecked());self.assertFalse(dialog.buttons['Capture contact'].isEnabled());dialog.verified.setChecked(True)
            until(lambda:dialog.buttons['Capture contact'].isEnabled());dialog.capture();self.assertEqual(len(dialog.samples),1)
            actual=dialog.samples[0]['joint_positions_rad'];matrix=forward_kinematics(dialog.root,actual,'pen_holder_link');expected=matrix[:3,3]+matrix[:3,:3]@np.array(contact()['xyz_m'])
            np.testing.assert_allclose(dialog.samples[0]['xyz_m'],expected,atol=1e-12)
            self.assertGreater(np.linalg.norm(expected-forward_kinematics(dialog.root,actual)[:3,3]),.06)
            dialog.samples=contacts();dialog.fit();self.assertIsNotNone(dialog.document,dialog.quality.text());dialog.save()
            self.assertTrue(table_plane.default_path().is_file());dialog.clear();dialog.load();self.assertEqual(len(dialog.samples),6);self.assertTrue(dialog.horizontal.isChecked());self.assertEqual(dialog.document['scene_role'],'workspace_floor')
            plan=self.plan([.02,-.03,.04,-.02,.01,.02])
            self.add_box('table_fixture',[.8,.4,.1])
            result=self.service(Trigger,'/pinchy_motion/activate_table_plane',Trigger.Request());self.assertTrue(result.success,result.message)
            self.pump(.4);self.assertIn('calibrated table active',self.status['scene'])
            old=self.wait(self.execute_client.send_goal_async(ExecutePlan.Goal(plan_id=plan.plan_id)),5);self.assertFalse(old.accepted)
            request=GetPlanningScene.Request();request.components.components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
            scene=self.service(GetPlanningScene,'/get_planning_scene',request).scene
            box=next(o for o in scene.world.collision_objects if o.id=='calibrated_table_patch');self.assertAlmostEqual(box.primitives[0].dimensions[2],.04)
            self.assertNotIn('example_floor',[o.id for o in scene.world.collision_objects]);self.assertIn('table_fixture',[o.id for o in scene.world.collision_objects])
            repeated=self.service(Trigger,'/pinchy_motion/activate_table_plane',Trigger.Request());self.assertTrue(repeated.success,repeated.message)
            self.assertEqual(list(box.primitives[0].dimensions[:2]),[1.2,1.2])
            self.assertAlmostEqual(box.pose.position.z+box.primitive_poses[0].position.z+.02,np.mean([r['xyz_m'][2] for r in contacts()]))
            self.assertTrue(json.loads(table_plane.default_path().read_text())['activated'])
            (self.folder/'table_report.json').write_text(json.dumps(dict(success=True,physical_motors_moved=False,on_demand_only=True,actual_feedback_captured=True,fit_saved=True,scene_patch_activated=True,old_preview_rejected=True),indent=2)+'\n')
        finally:
            if dialog is not None:dialog.close()
            for w in windows:
                w.busy=False
                if hasattr(w,'executing'):w.executing=False
                w.timer.stop();w.executor.shutdown();w.close()
            for n in nodes:n.destroy_node()


def load_tests(loader,tests,pattern):return unittest.TestSuite([loader.loadTestsFromTestCase(PlaneMath),PlaneSystem('test_on_demand_capture_fit_save_load_and_shared_scene_activation'),PlaneReloadSystem('test_activated_flat_table_reloads_without_placeholder_floor')])


class PlaneReloadSystem(CartesianFixture,unittest.TestCase):
    hardware=False
    @classmethod
    def setUpClass(cls):
        import xacro
        from ament_index_python.packages import get_package_share_directory
        cls.profile_folder=tempfile.TemporaryDirectory();cls.old_path=os.environ.get('PINCHY_TABLE_PLANE_CONFIG')
        path=Path(cls.profile_folder.name)/'table.json';os.environ['PINCHY_TABLE_PLANE_CONFIG']=str(path)
        model=xacro.process_file(str(Path(get_package_share_directory('pinchy_description'))/'urdf/pinchy_mock.urdf.xacro')).toxml()
        rows=contacts()
        for row in rows:row['xyz_m'][2]-=.02
        cls.saved=table_plane.profile(model,contact(),rows,.006,'base_parallel','workspace_floor');cls.saved['activated']=True
        table_plane.save(path,cls.saved)
        super().setUpClass()
    @classmethod
    def tearDownClass(cls):
        super().tearDownClass()
        if cls.old_path is None:os.environ.pop('PINCHY_TABLE_PLANE_CONFIG',None)
        else:os.environ['PINCHY_TABLE_PLANE_CONFIG']=cls.old_path
        cls.profile_folder.cleanup()
    def test_activated_flat_table_reloads_without_placeholder_floor(self):
        from moveit_msgs.srv import GetPlanningScene
        from moveit_msgs.msg import PlanningSceneComponents
        request=GetPlanningScene.Request();request.components.components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        scene=self.service(GetPlanningScene,'/get_planning_scene',request).scene
        self.assertNotIn('example_floor',[o.id for o in scene.world.collision_objects])
        table=next(o for o in scene.world.collision_objects if o.id=='calibrated_table_patch')
        top=table.pose.position.z+table.primitive_poses[0].position.z+table.primitives[0].dimensions[2]/2
        self.assertAlmostEqual(top,-self.saved['fit']['offset_m'])
        self.assertIn('example floor replaced by measured horizontal table',self.status['scene'])
        (self.folder/'table_reload_report.json').write_text(json.dumps(dict(success=True,table_top_z_m=top,placeholder_floor_removed=True,physical_motors_moved=False),indent=2)+'\n')

if __name__=='__main__':unittest.main()
