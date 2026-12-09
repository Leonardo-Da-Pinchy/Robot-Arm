#!/usr/bin/python3
"""Batch capability == /check_state_validity, state by state; mock stack, no hardware.

Compares the verdict and every reported contact for random states (self and
scene collisions), states pressed into the calibrated table (pen/table contacts
the force envelope relies on), out-of-scene extremes, and the empty-tool
attachment diff. Also records the per-state speed of both services.
"""
import json,math,os,time,unittest,xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from moveit_msgs.msg import AttachedCollisionObject,CollisionObject,RobotState
from moveit_msgs.srv import GetStateValidity
from sensor_msgs.msg import JointState
from pinchy_motion_interfaces.srv import CheckStates
from pinchy_motion.geometry import model_limits
from pinchy_motion.ik import BoundedIK
from pinchy_motion.tool_payload import PAYLOAD_ID
from test_cartesian import CartesianFixture,ROOT,JOINTS


def contact_key(c):
    r=lambda v:round(v,9)
    return (c.contact_body_1,c.contact_body_2,c.body_type_1,c.body_type_2,c.header.frame_id,
        r(c.position.x),r(c.position.y),r(c.position.z),r(c.normal.x),r(c.normal.y),r(c.normal.z),r(c.depth))


class BatchStateValiditySystem(CartesianFixture,unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ['PINCHY_TEST_CALIBRATED_MOCK']='1'
        super().setUpClass()

    def template(self,q,empty_tool=False):
        state=RobotState(joint_state=JointState(name=list(JOINTS),position=list(map(float,q))),is_diff=True)
        if empty_tool:
            removed=AttachedCollisionObject(link_name='pen_holder_link');removed.object.id=PAYLOAD_ID;removed.object.operation=CollisionObject.REMOVE
            state.attached_collision_objects=[removed]
        return state

    def stock(self,states,empty_tool=False):
        client=self.node.create_client(GetStateValidity,'/check_state_validity')
        self.assertTrue(client.wait_for_service(timeout_sec=8));results=[];began=time.monotonic()
        try:
            for q in states:
                response=self.wait(client.call_async(GetStateValidity.Request(group_name='arm',robot_state=self.template(q,empty_tool))),15)
                results.append((response.valid,sorted(map(contact_key,response.contacts))))
        finally:self.node.destroy_client(client)
        return results,time.monotonic()-began

    def batch(self,states,empty_tool=False,size=256):
        client=self.node.create_client(CheckStates,'/pinchy_motion/check_states')
        self.assertTrue(client.wait_for_service(timeout_sec=8),'batch capability not loaded by move_group');results=[];began=time.monotonic()
        try:
            for start in range(0,len(states),size):
                chunk=states[start:start+size]
                response=self.wait(client.call_async(CheckStates.Request(group_name='arm',robot_state=self.template(chunk[0],empty_tool),
                    joint_names=list(JOINTS),positions=[float(v) for q in chunk for v in q])),60)
                self.assertTrue(response.success,response.message);self.assertEqual(len(response.valid),len(chunk))
                self.assertEqual(len(response.contacts),len(response.contact_state))
                contacts=[[] for _ in chunk]
                for index,contact in zip(response.contact_state,response.contacts):contacts[index].append(contact_key(contact))
                results.extend((valid,sorted(c)) for valid,c in zip(response.valid,contacts))
        finally:self.node.destroy_client(client)
        return results,time.monotonic()-began

    def compare(self,name,states,empty_tool=False):
        stock,stock_s=self.stock(states,empty_tool);batch,batch_s=self.batch(states,empty_tool)
        mismatches=[i for i,(a,b) in enumerate(zip(stock,batch)) if a!=b]
        report=dict(name=name,states=len(states),invalid=sum(not v for v,_ in stock),contacts=sum(len(c) for _,c in stock),
            mismatches=len(mismatches),stock_ms_per_state=1000*stock_s/len(states),batch_ms_per_state=1000*batch_s/len(states))
        print(json.dumps(report),flush=True)
        with (self.folder/'batch_validity_report.jsonl').open('a') as f:f.write(json.dumps(report)+'\n')
        self.assertEqual(len(stock),len(batch))
        self.assertFalse(mismatches,f'{name}: first mismatch at {mismatches[:1]}: stock {stock[mismatches[0]] if mismatches else None} batch {batch[mismatches[0]] if mismatches else None}')
        return report

    def test_random_states_match(self):
        root=ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot();limits=model_limits(root)
        rng=np.random.default_rng(7);low=np.array([limits[n]['lower'] for n in JOINTS]);high=np.array([limits[n]['upper'] for n in JOINTS])
        states=(low+rng.random((1500,6))*(high-low)).tolist()
        report=self.compare('random',states)
        self.assertGreater(report['invalid'],50);self.assertLess(report['invalid'],1450)  # both kinds present

    def test_table_contact_states_match(self):
        # Mock stacks have no calibrated table patch: add a table box at the
        # calibrated height to this test's isolated live scene, so states pressed
        # into it give real pen/hand-table contacts in both services.
        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import PlanningScene
        from moveit_msgs.srv import ApplyPlanningScene
        from shape_msgs.msg import SolidPrimitive
        height=-json.loads((ROOT/'calibration/table_plane.json').read_text())['fit']['offset_m']
        table=CollisionObject(id='batch_test_table',operation=CollisionObject.ADD);table.header.frame_id='base_link'
        table.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.6,.6,.02])]
        pose=Pose();pose.position.z=height-.01;pose.orientation.w=1.;table.primitive_poses=[pose]
        scene=PlanningScene(is_diff=True);scene.world.collision_objects=[table]
        applied=self.service(ApplyPlanningScene,'/apply_planning_scene',ApplyPlanningScene.Request(scene=scene))
        self.assertTrue(applied.success)
        root=ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot();solver=BoundedIK(root,model_limits(root))
        circle=json.loads((ROOT/'src/pinchy_motion/examples/point_sets/09_tabletop_circle_100mm.json').read_text())
        q=np.array([-0.1427,-0.5676,0.4449,1.0354,-0.8023,0.0046]);states=[]
        for p in circle['waypoints'][::4]:
            target=np.eye(4);target[:3,3]=p['xyz'];target[:3,:3]=Rotation.from_euler('xyz',p['rpy_deg'],degrees=True).as_matrix()
            for depth in np.linspace(.004,-.010,15):  # 4 mm above to 10 mm into the table
                shifted=target.copy();shifted[2,3]+=depth
                found=solver.search(shifted,q,'tool_axis',budget=2.,position_tolerance=1e-6,angle_tolerance=1e-5)
                if found is not None:q=np.asarray(found);states.append(list(found))
        self.assertGreater(len(states),100)
        report=self.compare('table_contact',states)
        self.assertGreater(report['invalid'],20);self.assertGreater(report['contacts'],20)
        empty=self.compare('table_contact_empty_tool',states,empty_tool=True)
        self.assertLessEqual(empty['invalid'],report['invalid'])

    def test_single_state_and_bad_requests(self):
        q=[self.state[n] for n in JOINTS]
        self.compare('current_state',[q])
        client=self.node.create_client(CheckStates,'/pinchy_motion/check_states')
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=8))
            bad=self.wait(client.call_async(CheckStates.Request(group_name='arm',robot_state=self.template(q),joint_names=list(JOINTS),positions=q[:5])),15)
            self.assertFalse(bad.success)
            bad=self.wait(client.call_async(CheckStates.Request(group_name='arm',robot_state=self.template(q),joint_names=['nope']*6,positions=q)),15)
            self.assertFalse(bad.success)
            bad=self.wait(client.call_async(CheckStates.Request(group_name='not_a_group',robot_state=self.template(q),joint_names=list(JOINTS),positions=q)),15)
            self.assertFalse(bad.success)
        finally:self.node.destroy_client(client)



def load_tests(loader,tests,pattern):
    # Only this file's cases; test_cartesian's suite comes in with the fixture import.
    return unittest.TestSuite(BatchStateValiditySystem(name) for name in ('test_random_states_match','test_table_contact_states_match','test_single_state_and_bad_requests'))
if __name__=='__main__':unittest.main(verbosity=2)
