#!/usr/bin/python3
"""Platform geometry, real detector on rendered images, and isolated ROS tracking."""
import copy,json,math,os,signal,subprocess,tempfile,time,unittest
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from pinchy_perception.platform import Layout,estimate,CORNERS
ROOT=Path(__file__).resolve().parents[1]
K=np.array([[1000.,0.,640.],[0.,1000.,360.],[0.,0.,1.]])


def layout():return Layout.load(ROOT/'src/pinchy_perception/config/platform_nominal.yaml')


def scene(ids=(12,13),noise=0.):
    board=layout();transform=np.eye(4)
    transform[:3,:3]=Rotation.from_euler('y',15.,degrees=True).as_matrix()@board.tags[ids[0]]['transform'][:3,:3].T
    transform[:3,3]=[.02,.01,.4]
    return board,transform,observations(board,transform,ids,noise)


def observations(board,transform,ids,noise=0.):
    rng=np.random.default_rng(51);rows=[]
    for tag_id in ids:
        corners=cv2.projectPoints(board.tags[tag_id]['corners'],cv2.Rodrigues(transform[:3,:3])[0],transform[:3,3],K,np.zeros(5))[0].reshape(4,2)
        rows.append(dict(id=tag_id,corners=(corners+rng.normal(0,noise,corners.shape)).tolist(),hamming=0,decision_margin=100.))
    return rows


class PlatformMathTests(unittest.TestCase):
    def test_owner_cardinal_ids_and_unknown_south_slots(self):
        board=layout();self.assertEqual(list(board.tags),[12,13,11,10,14,15]);self.assertFalse(board.verified)
        for tag_id in [12,13]:self.assertGreater(board.tags[tag_id]['transform'][1,3],0)
        self.assertGreater(board.tags[12]['transform'][0,3],board.tags[13]['transform'][0,3])
        self.assertGreater(board.tags[11]['transform'][1,3],board.tags[10]['transform'][1,3])
        self.assertLess(board.tags[14]['transform'][0,3],0)
        self.assertGreater(board.tags[14]['transform'][1,3],board.tags[15]['transform'][1,3])
    def test_each_known_face_pair_recovers_full_pose(self):
        for ids in [(12,13),(11,10),(14,15)]:
            board,expected,rows=scene(ids);result=estimate(board,rows,K)
            np.testing.assert_allclose(result['transform'],expected,atol=1e-8)
            self.assertEqual(result['ids'],list(ids));self.assertLess(result['rms_px'],1e-6)
    def test_multiface_observation_uses_only_one_complete_face_pair(self):
        board=layout();eye=np.array([.4,.4,.2]);target=np.array([0.,0.,-.015]);z=target-eye;z/=np.linalg.norm(z)
        x=np.cross(z,[0.,0.,1.]);x/=np.linalg.norm(x);y=np.cross(z,x)
        expected=np.eye(4);expected[:3,:3]=np.vstack([x,y,z]);expected[:3,3]=-expected[:3,:3]@eye
        rows=observations(board,expected,[12,13,11,10]);rows[2]['corners']=(np.array(rows[2]['corners'])+[70.,40.]).tolist()
        result=estimate(board,rows,K);self.assertEqual(result['ids'],[12,13]);self.assertEqual(result['unused_ids'],[10,11]);np.testing.assert_allclose(result['transform'],expected,atol=1e-7)

    def test_third_tag_on_another_face_cannot_change_pair_pose(self):
        board,expected,rows=scene()
        baseline=estimate(board,rows,K)
        extra=observations(board,expected,[11])[0]
        extra['corners']=(np.asarray(extra['corners'])+[90.,-50.]).tolist()
        for detections in [rows+[extra],[extra]+rows,list(reversed(rows))+[extra]]:
            result=estimate(board,detections,K)
            self.assertEqual(result['ids'],[12,13]);self.assertEqual(result['unused_ids'],[11])
            self.assertEqual(result['face'],'north')
            np.testing.assert_allclose(result['transform'],baseline['transform'],atol=1e-8)

    def test_cross_face_only_observations_never_estimate_platform(self):
        board,expected,unused=scene()
        for ids in ([12,11],[12,11,14]):
            with self.assertRaisesRegex(ValueError,'same platform face'):
                estimate(board,observations(board,expected,ids),K)

    def test_current_pair_is_retained_and_falls_back_when_incomplete_or_bad(self):
        board=layout();eye=np.array([.4,.4,.2]);target=np.array([0.,0.,-.015]);z=target-eye;z/=np.linalg.norm(z)
        x=np.cross(z,[0.,0.,1.]);x/=np.linalg.norm(x);y=np.cross(z,x)
        expected=np.eye(4);expected[:3,:3]=np.vstack([x,y,z]);expected[:3,3]=-expected[:3,:3]@eye
        rows=observations(board,expected,[12,13,11,10])
        for pair in ([12,13],[11,10]):
            result=estimate(board,list(reversed(rows)),K,preferred_ids=pair)
            self.assertEqual(result['ids'],pair)
            np.testing.assert_allclose(result['transform'],expected,atol=1e-7)
        for remaining in ([r for r in rows if r['id']!=13],
                          [dict(r,decision_margin=0) if r['id']==13 else r for r in rows],
                          [dict(r,corners=(np.asarray(r['corners'])+[70.,40.]).tolist()) if r['id']==13 else r for r in rows]):
            result=estimate(board,remaining,K,preferred_ids=[12,13])
            self.assertEqual(result['ids'],[11,10])

    def test_explicit_layout_pairs_follow_planes_despite_print_rotation(self):
        data=copy.deepcopy(layout().data);source=layout();data.pop('rectangular_8')
        data['tags']=[]
        for tag_id,tag in source.tags.items():
            pose=tag['transform'].copy()
            if tag_id==13:pose[:3,:3]=pose[:3,:3]@Rotation.from_euler('z',180,degrees=True).as_matrix()
            data['tags'].append(dict(id=tag_id,size_m=tag['size_m'],xyz_m=pose[:3,3].tolist(),rpy_deg=Rotation.from_matrix(pose[:3,:3]).as_euler('xyz',degrees=True).tolist()))
        self.assertEqual(Layout(data).face_pairs,[(12,13),(11,10),(14,15)])

    def test_translation_does_not_become_rotation_when_tag_spacing_is_nominal(self):
        for ids in ((12,13),(11,10),(14,15)):
            board,expected,_=scene(ids);actual=copy.deepcopy(board)
            centers=np.array([board.tags[i]['transform'][:3,3] for i in ids]);midpoint=centers.mean(0)
            for tag_id,center in zip(ids,centers):
                shift=(center-midpoint)*(-.029)
                actual.tags[tag_id]['corners']+=shift
                actual.tags[tag_id]['transform'][:3,3]+=shift
            for distance in (.30,.40,.55,.70):
                pose=expected.copy();pose[:3,3]=[.02+.05*(distance-.3),.01,distance]
                result=estimate(board,observations(actual,pose,ids),K)
                np.testing.assert_allclose(result['transform'],pose,atol=1e-7)
                self.assertTrue(result['pair_spacing_refined'])
                self.assertAlmostEqual(result['fitted_pair_spacing_m']/result['nominal_pair_spacing_m'],.971,places=7)

    def test_spacing_refinement_still_tracks_real_rotations(self):
        board,expected,_=scene()
        for angle in (-12.,0.,12.):
            pose=expected.copy();pose[:3,:3]=Rotation.from_euler('z',angle,degrees=True).as_matrix()@expected[:3,:3]
            result=estimate(board,observations(board,pose,[12,13]),K)
            np.testing.assert_allclose(result['transform'],pose,atol=1e-7)

    def test_spacing_refinement_rejects_excessive_geometry_changes(self):
        board,expected,_=scene();actual=copy.deepcopy(board)
        centers=np.array([board.tags[i]['transform'][:3,3] for i in (12,13)]);midpoint=centers.mean(0)
        for tag_id,center in zip((12,13),centers):actual.tags[tag_id]['corners']+=(center-midpoint)*(-.3)
        with self.assertRaises(ValueError):estimate(board,observations(actual,expected,[12,13]),K)
    def test_noise_low_quality_unknown_duplicates_and_missing_tags(self):
        board,expected,rows=scene(noise=.1);result=estimate(board,rows,K)
        self.assertLess(np.linalg.norm(result['transform'][:3,3]-expected[:3,3]),.003)
        unknown=dict(rows[0],id=200);self.assertEqual(estimate(board,rows+[unknown],K)['ids'],[12,13])
        for bad in [rows[:1],rows+[rows[0]],[dict(rows[0],hamming=1),rows[1]],[dict(rows[0],decision_margin=0),rows[1]],[dict(rows[0],corners=[[math.nan,0.]]*4),rows[1]]]:
            with self.assertRaises(ValueError):estimate(board,bad,K)
        with self.assertRaises(ValueError):estimate(board,rows,np.full((3,3),np.nan))
    def test_layout_rejects_unconfigured_or_duplicate_ids_and_invalid_geometry(self):
        for change in [{'family':'tag16h5'},{'rectangular_8':dict(layout().data['rectangular_8'],ids={})},{'rectangular_8':dict(layout().data['rectangular_8'],tag_size_m=.2)},{'quality':dict(minimum_visible_tags=9)}]:
            data=copy.deepcopy(layout().data);data.update(change)
            with self.assertRaises(ValueError):Layout(data)
        data=copy.deepcopy(layout().data);data['rectangular_8']['ids']['NNW']=12
        with self.assertRaises(ValueError):Layout(data)
    def test_old_global_camera_timestamp_cannot_fall_back_to_fresh_receipt_time(self):
        from pinchy_perception.node import frame_timing
        meta=dict(sdk_timestamp_domain='timestamp_domain.global_time',sdk_timestamp_ms=997000.,stamp_source='host_receipt')
        stamp,received=frame_timing(1000_000_000_000,10.,9.99,meta)
        self.assertEqual(stamp,997_000_000_000);self.assertEqual(received,7.)
        self.assertEqual(meta['stamp_source'],'sdk_global_time');self.assertGreater(10.-received,layout().max_age)
        meta['sdk_timestamp_ms']=float('nan')
        with self.assertRaises(ValueError):frame_timing(1000_000_000_000,10.,9.99,meta)

    def test_stale_estimate_is_not_republished_or_restamped(self):
        import threading
        from types import SimpleNamespace
        from unittest.mock import Mock
        from pinchy_perception.node import PlatformTracker
        from visualization_msgs.msg import Marker
        packet=dict(received=time.monotonic()-1.,stamp_ns=1,sequence=1,observations=[],metadata={},estimate=dict(transform=np.eye(4),ids=[12,13],rms_px=0.,max_error_px=0.))
        node=SimpleNamespace(lock=threading.Lock(),latest=packet,published=-1,last_status=None,layout=layout(),source='synthetic',base='base_link',frame='camera_color_optical_frame',child='observed_platform',
            status_pub=Mock(),pose_pub=Mock(),base_pub=Mock(),markers_pub=Mock(),broadcaster=Mock(),detections_pub=Mock(),get_parameter=lambda n:SimpleNamespace(value=False))
        PlatformTracker.publish(node)
        status=json.loads(node.status_pub.publish.call_args.args[0].data)
        self.assertFalse(status['tracking_valid']);self.assertIn('fresh',status['reason'])
        node.pose_pub.publish.assert_not_called();node.broadcaster.sendTransform.assert_not_called()
        self.assertEqual(node.markers_pub.publish.call_args.args[0].markers[0].action,Marker.DELETEALL)

    def test_actual_pyapriltags_corner_convention_and_board_pose_on_rendered_tags(self):
        from pyapriltags import Detector
        board,expected,rows=scene();image=np.full((720,1280),255,np.uint8)
        dictionary=cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
        for obs in rows:
            # OpenCV's dictionary image uses a 180-degree rotation relative to
            # AprilRobotics' tag-local axes; preserve actual detector corner order.
            tile=cv2.rotate(cv2.aruco.drawMarker(dictionary,obs['id'],240),cv2.ROTATE_180)
            target=np.array(obs['corners'],np.float32)[[3,2,1,0]]
            source=np.array([[0,0],[239,0],[239,239],[0,239]],np.float32)
            warp=cv2.warpPerspective(tile,cv2.getPerspectiveTransform(source,target),(1280,720),borderValue=255)
            image=np.minimum(image,warp)
        for decimate in (1.,2.):
            detector=Detector(families='tag36h11',nthreads=1,quad_decimate=decimate,refine_edges=1)
            tags=detector.detect(image,estimate_tag_pose=True,camera_params=(K[0,0],K[1,1],K[0,2],K[1,2]),tag_size=.0238125)
            self.assertEqual({t.tag_id for t in tags},{12,13})
            actual=[dict(id=t.tag_id,corners=t.corners.tolist(),hamming=t.hamming,decision_margin=t.decision_margin) for t in tags]
            for tag in tags:
                projection=cv2.projectPoints(CORNERS*.0238125/2,cv2.Rodrigues(tag.pose_R)[0],tag.pose_t,K,np.zeros(5))[0].reshape(4,2)
                np.testing.assert_allclose(projection,tag.corners,atol=.5)
            result=estimate(board,actual,K)
            self.assertLess(np.linalg.norm(result['transform'][:3,3]-expected[:3,3]),.005)
            self.assertLess(Rotation.from_matrix(result['transform'][:3,:3].T@expected[:3,:3]).magnitude(),.05)


class PlatformROS(unittest.TestCase):
    layout_file=ROOT/'src/pinchy_perception/config/platform_nominal.yaml'
    expected_ids=[12,13]
    camera_quaternion=[0.,0.,0.,1.]
    expect_constrained=False
    expect_position_constrained=False
    def test_fresh_platform_tf_base_pose_and_tag_loss_invalidation(self):
        import rclpy
        from rclpy.qos import QoSProfile,DurabilityPolicy
        from geometry_msgs.msg import PoseStamped,TransformStamped
        from visualization_msgs.msg import MarkerArray,Marker
        from std_msgs.msg import String
        from tf2_ros import StaticTransformBroadcaster
        from rcl_interfaces.srv import SetParameters
        from rcl_interfaces.msg import Parameter,ParameterValue,ParameterType
        domain=220+os.getpid()%10
        with tempfile.TemporaryDirectory() as folder:
            env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOG_DIR=str(Path(folder)/'logs'))
            log=(Path(folder)/'node.log').open('w')
            process=subprocess.Popen(['ros2','run','pinchy_perception','platform_tracker','--ros-args','-p','source:=synthetic','-p','layout:='+str(self.layout_file)],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            rclpy.init(domain_id=domain);node=rclpy.create_node('platform_integration_test');status=[];poses=[];base=[];frames=[];deletes=[]
            broadcaster=StaticTransformBroadcaster(node);tf=TransformStamped();tf.header.frame_id='base_link';tf.child_frame_id='camera_color_optical_frame';tf.transform.rotation.x,tf.transform.rotation.y,tf.transform.rotation.z,tf.transform.rotation.w=self.camera_quaternion;tf.transform.translation.x=.1;broadcaster.sendTransform(tf)
            node.create_subscription(String,'/pinchy_perception/status',lambda m:status.append(json.loads(m.data)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            node.create_subscription(PoseStamped,'/pinchy_perception/platform_pose',poses.append,10)
            node.create_subscription(PoseStamped,'/pinchy_perception/platform_pose_base',base.append,10)
            from tf2_msgs.msg import TFMessage
            node.create_subscription(TFMessage,'/tf',lambda m:frames.extend(m.transforms),10)
            node.create_subscription(MarkerArray,'/pinchy_perception/platform_markers',lambda m:deletes.extend([a for a in m.markers if a.action==Marker.DELETEALL]),10)
            def until(predicate,seconds=15):
                end=time.monotonic()+seconds
                while not predicate() and time.monotonic()<end and process.poll() is None:rclpy.spin_once(node,timeout_sec=.05)
                self.assertTrue(predicate(),(Path(folder)/'node.log').read_text()[-2500:])
            try:
                until(lambda:status and status[-1]['tracking_valid'] and base and frames)
                self.assertFalse(status[-1]['registration_ready']);self.assertTrue(status[-1]['mock_only'])
                self.assertEqual(status[-1]['used_ids'],self.expected_ids);self.assertEqual(poses[-1].header.frame_id,'camera_color_optical_frame')
                self.assertEqual(status[-1]['selected_face'],'north');self.assertEqual(status[-1]['unused_ids'],[])
                self.assertEqual(status[-1]['orientation_constrained'],self.expect_constrained)
                self.assertEqual(status[-1]['position_constrained'],self.expect_position_constrained)
                if self.expect_constrained:
                    for message in base:
                        q=message.pose.orientation
                        np.testing.assert_allclose(Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix(),np.eye(3),atol=1e-12)
                self.assertEqual(frames[-1].child_frame_id,'observed_platform')
                client=node.create_client(SetParameters,'/pinchy_platform_tracker/set_parameters');self.assertTrue(client.wait_for_service(timeout_sec=5))
                request=SetParameters.Request(parameters=[Parameter(name='synthetic_visible',value=ParameterValue(type=ParameterType.PARAMETER_BOOL,bool_value=False))])
                future=client.call_async(request);until(future.done);self.assertTrue(future.result().results[0].successful)
                until(lambda:status and not status[-1]['tracking_valid'] and deletes)
                count=len(poses);end=time.monotonic()+.6
                while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
                self.assertEqual(len(poses),count)
            finally:
                os.killpg(process.pid,signal.SIGINT)
                try:process.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
                log.close();node.destroy_node();rclpy.shutdown()


class PlatformAppLaunch(unittest.TestCase):
    def test_both_mock_applications_compose_tracker_without_real_camera(self):
        import rclpy
        from std_msgs.msg import String
        from rclpy.qos import QoSProfile,DurabilityPolicy
        reports=[]
        for package,file,ui in [('pinchy_moveit_config','mock_motion.launch.py','panel'),('pinchy_jobs','mock_jobs.launch.py','job_panel')]:
            with tempfile.TemporaryDirectory() as folder:
                domain=220+os.getpid()%8;env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOG_DIR=str(Path(folder)/'logs'),PINCHY_TABLE_PLANE_CONFIG=str(Path(folder)/'mock_table.json'))
                log=(Path(folder)/'launch.log').open('w');command=['ros2','launch',package,file,'rviz:=false',ui+':=false','platform_tracking:=true','camera_view:=false','platform_layout:='+str(ROOT/'src/pinchy_perception/config/platform_nominal.yaml')]
                if package=='pinchy_jobs':command.append('grabber:=false')
                process=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                rclpy.init(domain_id=domain);node=rclpy.create_node('platform_composition_test');seen=[]
                node.create_subscription(String,'/pinchy_perception/status',lambda m:seen.append(json.loads(m.data)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
                try:
                    end=time.monotonic()+30
                    while time.monotonic()<end and not any(s['tracking_valid'] and s['base_transform_available'] for s in seen):rclpy.spin_once(node,timeout_sec=.05)
                    self.assertTrue(any(s['tracking_valid'] and s['base_transform_available'] for s in seen),(Path(folder)/'launch.log').read_text()[-2000:])
                    self.assertTrue(all(s['source']=='synthetic' and not s['registration_ready'] for s in seen))
                    reports.append(dict(application=package,synthetic_only=True,base_pose_available=True,physical_motors_moved=False))
                finally:
                    os.killpg(process.pid,signal.SIGINT)
                    try:process.wait(timeout=12)
                    except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
                    log.close();node.destroy_node();rclpy.shutdown()
        Path('/tmp/pinchy-platform-composition-report.json').write_text(json.dumps(reports,indent=2)+'\n')


if __name__=='__main__':unittest.main()
