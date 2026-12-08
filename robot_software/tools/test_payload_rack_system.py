#!/usr/bin/python3
"""Owner vertical paths: native collision rejection diagnosis, isolated mock only."""
import json,tempfile,unittest,xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
from test_jobs_system import JobSystem
from pinchy_motion import rack_teaching as rt
from pinchy_motion import tool_payload as payload
from migrate_payload_references import verify
from pinchy_motion.pickup import normalize_pickup,poses
from pinchy_motion.pickup_transit import ROOT,defaults
from pinchy_motion.rack_insertion import prepare_corridor,axial_path
from pinchy_motion.ik import BoundedIK
from pinchy_bringup.control_contract import JOINTS,model_limits
from migrate_table_for_2026_12_02 import calibrated
from moveit_msgs.srv import GetStateValidity,GetPlanningScene
from moveit_msgs.msg import RobotState
from sensor_msgs.msg import JointState

class PayloadRackSystem(JobSystem):
    def test_empty_vertical_corridors_and_loaded_collision(self):
        model=calibrated((ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text(),json.loads((ROOT/'calibration/arm.json').read_text()));root=ET.fromstring(model);limits=model_limits(model);solver=BoundedIK(root,limits);client=self.node.create_client(GetStateValidity,'/check_state_validity');self.assertTrue(client.wait_for_service(timeout_sec=8))
        rejected=[]
        def check(states,*unused):
            states=list(states)
            for i in range(0,len(states),4):
                futures=[client.call_async(GetStateValidity.Request(group_name='arm',contacts=True,max_contacts=20,robot_state=payload.state(server,RobotState(joint_state=JointState(name=list(JOINTS),position=list(map(float,q))))))) for q in states[i:i+4]]
                for f in futures:
                    response=self.wait(f,8)
                    if not response.valid:
                        rejected.append(dict(q=list(map(float,states[i+futures.index(f)])),contacts=[dict(a=c.contact_body_1,b=c.contact_body_2,p=[c.position.x,c.position.y,c.position.z]) for c in response.contacts]))
        server=NS(hardware=False,model=model,root=root,ik_solver=solver,limits=limits,valid=lambda q:None,validate_states=check,stop_requested=False,model_changed=False)
        scene_client=self.node.create_client(GetPlanningScene,'/get_planning_scene');self.assertTrue(scene_client.wait_for_service(timeout_sec=8));scene_request=GetPlanningScene.Request();scene_request.components.components=4
        payload.verify_scene(server,self.wait(scene_client.call_async(scene_request),8).scene);self.node.destroy_client(scene_client)
        verify((ROOT/'docs/validation/pickup_payload_2026_12_07/model_before.urdf').read_text(),(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text())
        context=payload.begin('empty')
        owner=json.loads((ROOT/'docs/validation/vertical_pickup_2026_12_07/owner_captures_before.json').read_text());report={}
        try:
            with tempfile.TemporaryDirectory() as folder,patch.object(rt,'PATH',Path(folder)/'rack.json'):
                for holder,original in owner['holders'].items():
                    record=json.loads(json.dumps(original));record['model_signature']=rt.signature(root);record.update(active=True,warnings_accepted=True,planning_mode='top_vertical',vertical_span_m=rt.vertical_span(root,record),approach_above_m=.020,world_xy_offset_m=[-.0005,0.] if holder=='pen_hole_1' else [0.,0.])
                    rt.save_holder(holder,record)
                    settings=normalize_pickup(dict(holder=holder));top,bottom=poses(root,settings)
                    initial=record['snapshots']['top']['joint_radians'];q=solver.search(top,initial,'tool_axis',budget=.5,attempts=4,position_tolerance=1e-6,angle_tolerance=1e-5)
                    self.assertIsNotNone(q)
                    rejected.clear()
                    from pinchy_motion.rack_transfer import rack_path
                    stage=np.radians(defaults()['staging_joint_deg']).tolist()
                    transfer,_=rack_path(server,stage,top,holder,'approach',settings)
                    np.testing.assert_allclose(solver.evaluate(transfer.joint_trajectory.points[-1].positions)[0][:3,3],top[:3,3],atol=.000002)
                    corridor=server.last_rack_corridor
                    with patch.object(solver,'search',side_effect=AssertionError('Repeat cached approach must not solve IK')):
                        rack_path(server,stage,top,holder,'approach',settings)

                    reverse=axial_path(server,corridor['positions'][-1],top,settings,corridor,settings['speed_m_s'])
                    np.testing.assert_allclose(reverse.joint_trajectory.points[-1].positions,q,atol=1e-6)
                    # Partial-contact extraction follows the same verified world-Z line.
                    reverse=axial_path(server,corridor['positions'][len(corridor['positions'])//2],top,settings,corridor,settings['speed_m_s'])
                    np.testing.assert_allclose(reverse.joint_trajectory.points[-1].positions,q,atol=1e-6)
                    fixed=payload.begin('vertical_extract')
                    try:
                        with patch.object(solver,'search',side_effect=AssertionError('Fixed withdrawal must reuse stored joints')):
                            reverse=axial_path(server,corridor['positions'][-1],top,settings,corridor,settings['speed_m_s'],fixed_branch=True)
                            np.testing.assert_allclose(reverse.joint_trajectory.points[-1].positions,q,atol=1e-6)
                    finally:payload.end(fixed)
                    report[holder]=dict(geometric_continuation=True,collision_free=not bool(rejected),first_rejection=rejected[0] if rejected else None)
                    self.assertFalse(rejected,report[holder])
                    # Restore loaded geometry on the exact first-contact pose
                    # from the earlier diagnosis; this must remain rejected.
                    bad=json.loads((ROOT/'docs/validation/vertical_pickup_2026_12_07/native_collision_report.json').read_text())[holder]['first_rejection']['q']
                    loaded=payload.begin('loaded')
                    try:check([bad])
                    finally:payload.end(loaded)
                    self.assertTrue(rejected,'Loaded pen collision must still be enforced')
                    report[holder]['loaded_collision_rejected']=True
                    report[holder]['empty_corridor_samples']=len(corridor['positions'])
                    report[holder]['approach_above_saved_top_mm']=20.
                    report[holder]['joint_transfer_collision_free']=True
                    from pinchy_motion.pickup import drop_pose
                    np.testing.assert_allclose(drop_pose(root,holder),top,atol=1e-12)
                    rejected.clear();loaded=payload.begin('loaded')
                    try:
                        with patch.object(solver,'search',side_effect=AssertionError('Shared hover/drop cache must not solve IK')):drop,_=rack_path(server,stage,drop_pose(root,holder),holder,'drop')
                        self.assertFalse(rejected,'Loaded drop transfer collided: '+str(rejected[:1]))
                        np.testing.assert_allclose(solver.evaluate(drop.joint_trajectory.points[-1].positions)[0][:3,3],top[:3,3],atol=.000002)
                    finally:payload.end(loaded)
                    report[holder]['drop_equals_pickup_approach']=True
                    report[holder]['loaded_drop_transfer_checked']=True
                    report[holder]['fixed_extraction_without_ik_search']=True
                    # Bare-tool mode must retain collisions with new objects.
                    from pinchy_motion.geometry import forward_kinematics
                    center=forward_kinematics(root,dict(zip(JOINTS,q)),'pen_holder_link')[:3,3].tolist()
                    rejected.clear();self.add_box('bare-tool-obstacle',center,size=.05)
                    fixed=payload.begin('vertical_extract')
                    try:check([q]);self.assertTrue(rejected,'Bare hand/environment collision disappeared')
                    finally:payload.end(fixed);self.add_box('bare-tool-obstacle',[0.,0.,0.],remove=True)
                    report[holder]['new_obstacle_rejected']=True
                    print(holder,'empty full/partial extraction passed; loaded collision rejected',flush=True)
                (ROOT/'docs/validation/pickup_payload_2026_12_07/native_report.json').write_text(json.dumps(report,indent=2)+'\n')

        finally:payload.end(context);self.node.destroy_client(client)

def load_tests(loader,tests,pattern):return unittest.TestSuite([PayloadRackSystem('test_empty_vertical_corridors_and_loaded_collision')])
if __name__=='__main__':unittest.main()
