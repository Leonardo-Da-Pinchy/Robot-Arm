"""One-face body registration preserves camera calibration and other faces."""
import copy,json,unittest
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from pinchy_perception.platform import Layout,estimate
from calibrate_platform_face import fit_face,fit_face_references
from test_platform_tracking import observations,K

ROOT=Path(__file__).resolve().parents[1]
class FaceRegistrationTests(unittest.TestCase):
    def setUp(self):
        self.data=copy.deepcopy(Layout.load(ROOT/'calibration/platform_tags.yaml').data)
        self.data.pop('face_registration',None)
        self.nominal=Layout(self.data)
        self.camera=np.array(json.loads((ROOT/'calibration/camera_extrinsics.json').read_text())['base_from_color_optical'])
        self.registration=dict(xy_m=[-.004,.003],yaw_deg=4.)
        actual=copy.deepcopy(self.data);actual['face_registration']={'south':self.registration};self.actual=Layout(actual)
    def target(self,angle,xy):
        pose=np.eye(4);pose[:3,:3]=Rotation.from_euler('z',angle,degrees=True).as_matrix();pose[:3,3]=[*xy,self.actual.fixed_height_m];return pose
    def test_face_datum_changes_exactly_one_pair_and_keeps_pairing(self):
        for i in (16,17,18,19,22,23):np.testing.assert_array_equal(self.actual.tags[i]['transform'],self.nominal.tags[i]['transform'])
        self.assertEqual(self.nominal.face_pairs,self.actual.face_pairs)
        self.assertFalse(np.allclose(self.actual.tags[20]['transform'],self.nominal.tags[20]['transform']))
    def test_confirmed_pose_recovers_datum_and_other_poses_translate_and_rotate(self):
        pose=self.target(-90,(.36,-.04));rows=observations(self.actual,np.linalg.inv(self.camera)@pose,[20,21]);intr=dict(fx=K[0,0],fy=K[1,1],cx=K[0,2],cy=K[1,2]);capture=dict(intrinsics=intr,frames=[dict(tags=rows)]*15)
        fit=fit_face(self.data,'south',self.camera,pose,capture)
        np.testing.assert_allclose(fit['registration']['xy_m'],self.registration['xy_m'],atol=1e-7)
        self.assertAlmostEqual(fit['registration']['yaw_deg'],4.,places=5)
        self.assertTrue(fit['camera_transform_unchanged'])
        data=copy.deepcopy(self.data);data['face_registration']={'south':fit['registration']};data['rectangular_8']['face_pair_spacing_m']['south']=fit['pair_spacing_m'];layout=Layout(data)
        r=self.camera[:3,:3];plane=dict(origin=r.T@(np.array([0,0,layout.fixed_height_m])-self.camera[:3,3]),basis=r.T[:,:2]);rotations=np.array([r.T@b for b in layout.fixed_base_rotations])
        for angle,xy in [(-90,(.26,-.04)),(-90,(.46,-.04)),(-63,(.36,-.04))]:
            target=self.target(angle,xy);rows=observations(self.actual,np.linalg.inv(self.camera)@target,[20,21]);result=estimate(layout,rows,K,fixed_rotation=rotations,translation_plane=plane)
            np.testing.assert_allclose(self.camera@result['transform'],target,atol=1e-7)
    def test_translated_references_recover_3d_face_height_and_tilt(self):
        datum=dict(xyz_m=[.002,-.001,.0008],rpy_deg=[-.8,-1.1,-2.])
        data=copy.deepcopy(self.data);data['face_registration']={'south':datum};actual=Layout(data)
        refs=[];intr=dict(fx=K[0,0],fy=K[1,1],cx=K[0,2],cy=K[1,2])
        for x in (.36,.46):
            target=self.target(-90,(x,-.04));rows=observations(actual,np.linalg.inv(self.camera)@target,[20,21])
            refs.append(dict(target_base_from_platform=target.tolist(),capture=dict(intrinsics=intr,frames=[dict(tags=rows)]*15)))
        fit=fit_face_references(self.data,'south',self.camera,refs)
        np.testing.assert_allclose(fit['registration']['xyz_m'],datum['xyz_m'],atol=1e-7)
        np.testing.assert_allclose(fit['registration']['rpy_deg'],datum['rpy_deg'],atol=1e-5)
        with self.assertRaisesRegex(ValueError,'span at least'):fit_face_references(self.data,'south',self.camera,[refs[0],refs[0]])

    def test_confirmed_face_corners_and_rendered_gray_grid_alignment(self):
        from build_hand_v4_assets import read_stl
        from pinchy_perception.node import markers
        from builtin_interfaces.msg import Time
        mesh=read_stl(ROOT/'src/pinchy_description/meshes/2026_12_08_objects/Platform_v3.stl').reshape(-1,3)
        layout=Layout.load(ROOT/'calibration/platform_tags.yaml')
        for face in ('south','south_far','east'):
            path=('docs/validation/platform_south_face_2026_12_08/far_reference.json' if face=='south_far' else 'docs/validation/platform_'+face+'_face_2026_12_08/reference.json')
            reference=json.loads((ROOT/path).read_text())
            expected=[.4,-.1] if face=='south_far' else [.3,-.1]
            self.assertEqual(reference['target_corner_base_xy_m'],expected)
            camera=np.array(reference['base_from_color_optical']);r=camera[:3,:3]
            target=np.array(reference['target_base_from_platform'])
            corners=np.array([[x,y,0] for x in (-.1190625/2,.1190625/2) for y in (-.1190625/2,.1190625/2)])
            local_corner=corners[np.argmin((corners@target[:3,:3].T)[:,:2].sum(1))]
            plane=dict(origin=r.T@(np.array([0,0,layout.fixed_height_m])-camera[:3,3]),basis=r.T[:,:2]);rotations=np.array([r.T@b for b in layout.fixed_base_rotations]);i=reference['capture']['intrinsics'];k=np.array([[i['fx'],0,i['cx']],[0,i['fy'],i['cy']],[0,0,1.]])
            ids=[i for i,t in layout.tags.items() if t['face']==face.replace('_far','')]
            for frame in reference['capture']['frames'][::5]:
                if any(t.get('hamming',0)!=0 for t in frame['tags'] if t['id'] in ids):continue
                result=estimate(layout,frame['tags'],k,fixed_rotation=rotations,translation_plane=plane)
                world=camera@result['transform'];corner=world@np.r_[local_corner,1.]
                self.assertLess(np.linalg.norm(corner[:2]-expected),.002)
                self.assertLess(Rotation.from_matrix(target[:3,:3].T@world[:3,:3]).magnitude(),np.deg2rad(.8))
                marker=markers(result['transform'],Time(),'camera_color_optical_frame',layout,False).markers[3]
                q=marker.pose.orientation;p=marker.pose.position
                mr=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
                vertices=(mesh*np.array([marker.scale.x,marker.scale.y,marker.scale.z]))@mr.T+[p.x,p.y,p.z]
                bounds=(vertices@camera[:3,:3].T+camera[:3,3]).min(0)
                self.assertLess(np.linalg.norm(bounds[:2]-expected),.0015)

    def test_multireference_face_spacing_stays_constant_during_motion(self):
        layout=Layout.load(ROOT/'calibration/platform_tags.yaml');r=self.camera[:3,:3]
        plane=dict(origin=r.T@(np.array([0,0,layout.fixed_height_m])-self.camera[:3,3]),basis=r.T[:,:2]);rotations=np.array([r.T@b for b in layout.fixed_base_rotations])
        for x,angle in ((.25,-90),(.35,-73),(.45,-90)):
            target=self.target(angle,(x,-.04));rows=observations(layout,np.linalg.inv(self.camera)@target,[20,21],noise=.03)
            result=estimate(layout,rows,K,fixed_rotation=rotations,translation_plane=plane)
            self.assertFalse(result['pair_spacing_refined'])
            self.assertEqual(result['fitted_pair_spacing_m'],result['nominal_pair_spacing_m'])
            self.assertLess(np.linalg.norm((self.camera@result['transform'])[:3,3]-target[:3,3]),.001)
        self.assertTrue(layout.refine_spacing_for([16,17]))

    def test_inconsistent_old_reference_is_rejected(self):
        folder=ROOT/'docs/validation/platform_south_face_2026_12_08'
        refs=[json.loads((folder/name).read_text()) for name in ('reference_superseded_inconsistent.json','far_reference.json')]
        with self.assertRaisesRegex(ValueError,'registration bounds'):
            fit_face_references(self.data,'south',self.camera,refs)

    def test_invalid_datums_are_rejected(self):
        for record in [dict(xy_m=[.02,0],yaw_deg=0),dict(xy_m=[0,0],yaw_deg=11),dict(xy_m=[0,float('nan')],yaw_deg=0)]:
            data=copy.deepcopy(self.data);data['face_registration']={'south':record}
            with self.assertRaises(ValueError):Layout(data)

if __name__=='__main__':unittest.main()
