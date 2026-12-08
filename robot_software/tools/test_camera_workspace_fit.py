"""Multi-placement camera fit, rigid model overlay and planar replay checks."""
import copy,importlib.util,json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from fit_camera_workspace import fit
from pinchy_perception.platform import Layout,estimate
from camera_extrinsics import apply
from test_arm_model import fk

ROOT=Path(__file__).resolve().parents[1]
EVIDENCE=ROOT/'docs/validation/platform_multireference_2026_12_08'


class CameraWorkspaceFitTests(unittest.TestCase):
    def test_synthetic_references_recover_one_camera_pose(self):
        layout=Layout.load(ROOT/'src/pinchy_perception/config/platform_square_16_23.yaml')
        initial=np.array(json.loads((EVIDENCE/'dataset.json').read_text())['initial_camera'])
        truth=initial.copy();truth[:3,:3]=Rotation.from_rotvec([.005,-.004,.018]).as_matrix()@initial[:3,:3]
        truth[:2,3]+=[.003,-.002];height=.031;scale=.99
        local=np.vstack([layout.tags[i]['corners'] for i in [16,17]])
        centers=np.array([layout.tags[i]['transform'][:3,3] for i in [16,17]])
        local+=(scale-1)*np.repeat(centers-centers.mean(0),4,axis=0)
        r=Rotation.from_euler('z',90,degrees=True).as_matrix();h=.1190625/2
        intr=dict(fx=384.5,fy=384.,cx=328.,cy=241.)
        references=[]
        for index,target in enumerate(([.2,-.1],[.4,-.1],[.2,.1])):
            world=local@r.T+np.array([target[0]+h,target[1]+h,height]);p=(world-truth[:3,3])@truth[:3,:3]
            pixels=np.column_stack((intr['fx']*p[:,0]/p[:,2]+intr['cx'],intr['fy']*p[:,1]/p[:,2]+intr['cy']))
            frame=dict(tags=[dict(id=i,corners=pixels[j*4:j*4+4].tolist(),decision_margin=100.,hamming=0) for j,i in enumerate([16,17])])
            references.append(dict(name=str(index),corner_base_xy_m=target,yaw_deg=90,capture=dict(intrinsics=intr,frames=[frame]*6)))
        result=fit(layout,references,initial)
        np.testing.assert_allclose(result['base_from_color_optical'],truth,atol=1e-7)
        self.assertAlmostEqual(result['surface_height_m'],height,places=7)
        self.assertLess(result['global_rms_px'],1e-6)

    def test_collinear_references_are_not_a_workspace_calibration(self):
        data=copy.deepcopy(json.loads((EVIDENCE/'dataset.json').read_text()))
        for ref in data['references']:ref['corner_base_xy_m'][1]=-.1
        with self.assertRaisesRegex(ValueError,'both workspace directions'):
            fit(Layout.load(ROOT/'calibration/platform_tags.yaml'),data['references'],np.array(data['initial_camera']))

    def test_rigid_camera_overlay_changes_only_mount_and_preserves_optics(self):
        root=ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot();before=copy.deepcopy(root)
        desired=np.array(json.loads((EVIDENCE/'fit.json').read_text())['base_from_color_optical'])
        profile=dict(schema_version=1,frame='base_link',enabled=True,mode='rigid_camera_pose',base_from_color_optical=desired.tolist())
        apply(root,profile);np.testing.assert_allclose(fk(root,{})['camera_color_optical_frame'],desired,atol=1e-12)
        before.find("joint[@name='camera_link_fixed']/origin").attrib.update(root.find("joint[@name='camera_link_fixed']/origin").attrib)
        self.assertEqual(ET.tostring(before),ET.tostring(root))
        desired[0,0]*=1.1
        with self.assertRaises(ValueError):apply(root,{**profile,'base_from_color_optical':desired.tolist()})

    def test_independent_far_left_reference_is_within_two_mm(self):
        fit_result=json.loads((EVIDENCE/'fit.json').read_text());reference=json.loads((EVIDENCE/'holdout.json').read_text())
        camera=np.array(fit_result['base_from_color_optical']);data=copy.deepcopy(Layout.load(ROOT/'calibration/platform_tags.yaml').data);data['orientation_constraint'].update(mode='fixed',yaw_offsets_deg=[0,90,180,270])
        data['rectangular_8']['face_pair_spacing_m']['north']=fit_result['pair_spacing_m']
        data['position_constraint']=dict(enabled=True,frame='base_link',height_m=fit_result['surface_height_m']);layout=Layout(data)
        rots=np.array([camera[:3,:3].T@r for r in layout.fixed_base_rotations])
        plane=dict(origin=camera[:3,:3].T@(np.array([0,0,layout.fixed_height_m])-camera[:3,3]),basis=camera[:3,:3].T[:,:2])
        i=reference['capture']['intrinsics'];k=np.array([[i['fx'],0,i['cx']],[0,i['fy'],i['cy']],[0,0,1.]])
        for frame in reference['capture']['frames'][::5]:
            pose=camera@estimate(layout,frame['tags'],k,fixed_rotation=rots,translation_plane=plane)['transform']
            corner=pose@np.array([-.1190625/2,.1190625/2,0.,1.])
            self.assertLess(np.linalg.norm(corner[:2]-reference['corner_base_xy_m']),.002)

    def test_independent_middle_row_with_multiple_faces_is_within_two_mm(self):
        camera=np.array(json.loads((EVIDENCE/'fit.json').read_text())['base_from_color_optical'])
        data=copy.deepcopy(Layout.load(ROOT/'calibration/platform_tags.yaml').data);data['orientation_constraint'].update(mode='fixed',yaw_offsets_deg=[0,90,180,270])
        layout=Layout(data)
        rots=np.array([camera[:3,:3].T@r for r in layout.fixed_base_rotations])
        plane=dict(origin=camera[:3,:3].T@(np.array([0,0,layout.fixed_height_m])-camera[:3,3]),basis=camera[:3,:3].T[:,:2])
        for name in ('middle_left','middle_right'):
            reference=json.loads((EVIDENCE/(name+'.json')).read_text())
            i=reference['capture']['intrinsics'];k=np.array([[i['fx'],0,i['cx']],[0,i['fy'],i['cy']],[0,0,1.]])
            for frame in reference['capture']['frames'][::5]:
                result=estimate(layout,frame['tags'],k,fixed_rotation=rots,translation_plane=plane)
                corner=camera@result['transform']@np.array([-.1190625/2,.1190625/2,0.,1.])
                self.assertLess(np.linalg.norm(corner[:2]-reference['corner_base_xy_m']),.002)

    def test_grid_view_uses_shared_displays_with_orthographic_projection(self):
        spec=importlib.util.spec_from_file_location('grid_planning_stack',ROOT/'src/pinchy_moveit_config/scripts/planning_stack.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        normal=module.visualization_config();grid=module.visualization_config(grid_view=True)
        self.assertEqual(normal['Visualization Manager']['Displays'],grid['Visualization Manager']['Displays'])
        self.assertEqual(grid['Visualization Manager']['Views']['Current']['Class'],'rviz_default_plugins/TopDownOrtho')
        self.assertTrue(any(v['Class']=='rviz_default_plugins/Orbit' for v in grid['Visualization Manager']['Views']['Saved']))

    def test_planar_slides_keep_height_and_orientation_constant(self):
        camera=np.array(json.loads((EVIDENCE/'fit.json').read_text())['base_from_color_optical'])
        data=copy.deepcopy(Layout.load(ROOT/'calibration/platform_tags.yaml').data);data['orientation_constraint'].update(mode='fixed',yaw_offsets_deg=[0,90,180,270])
        data['position_constraint']=dict(enabled=True,frame='base_link',height_m=.031)
        layout=Layout(data);rots=np.array([camera[:3,:3].T@r for r in layout.fixed_base_rotations])
        plane=dict(origin=camera[:3,:3].T@(np.array([0,0,.031])-camera[:3,3]),basis=camera[:3,:3].T[:,:2])
        from test_platform_tracking import observations,K
        for x,y in ((.25,-.04),(.35,-.04),(.45,-.04),(.35,.16)):
            world=np.eye(4);world[:3,:3]=Rotation.from_euler('z',90,degrees=True).as_matrix();world[:3,3]=[x,y,.031]
            rows=observations(layout,np.linalg.inv(camera)@world,[16,17],noise=.1)
            result=estimate(layout,rows,K,fixed_rotation=rots,translation_plane=plane)
            actual=camera@result['transform'];self.assertAlmostEqual(actual[2,3],.031,places=12)
            np.testing.assert_allclose(actual[:3,:3],world[:3,:3],atol=1e-12)
            self.assertLess(np.linalg.norm(actual[:2,3]-world[:2,3]),.001)
        with self.assertRaisesRegex(ValueError,'Tracking plane requires'):
            estimate(layout,rows,K,fixed_rotation=rots)


if __name__=='__main__':unittest.main()
