#!/usr/bin/python3
"""Owner vertical paths: native collision rejection diagnosis, isolated mock only."""
import json,tempfile,unittest,xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
from test_jobs_system import JobSystem
from pinchy_motion import rack_teaching as rt
from pinchy_motion.pickup import normalize_pickup,poses
from pinchy_motion.pickup_transit import ROOT,defaults
from pinchy_motion.rack_insertion import prepare_corridor,axial_path
from pinchy_motion.ik import BoundedIK
from pinchy_bringup.control_contract import JOINTS,model_limits
from migrate_table_for_2026_12_02 import calibrated
from moveit_msgs.srv import GetStateValidity
from moveit_msgs.msg import RobotState
from sensor_msgs.msg import JointState

class VerticalRackSystem(JobSystem):
    def test_owner_top_vertical_corridors(self):
        model=calibrated((ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text(),json.loads((ROOT/'calibration/arm.json').read_text()));root=ET.fromstring(model);limits=model_limits(model);solver=BoundedIK(root,limits);client=self.node.create_client(GetStateValidity,'/check_state_validity');self.assertTrue(client.wait_for_service(timeout_sec=8))
        rejected=[]
        def check(states,*unused):
            states=list(states)
            for i in range(0,len(states),4):
                futures=[client.call_async(GetStateValidity.Request(group_name='arm',contacts=True,max_contacts=20,robot_state=RobotState(joint_state=JointState(name=list(JOINTS),position=list(map(float,q)))))) for q in states[i:i+4]]
                for f in futures:
                    response=self.wait(f,8)
                    if not response.valid:
                        rejected.append(dict(q=list(map(float,states[i+futures.index(f)])),contacts=[dict(a=c.contact_body_1,b=c.contact_body_2,p=[c.position.x,c.position.y,c.position.z]) for c in response.contacts]))
        server=NS(root=root,ik_solver=solver,limits=limits,valid=lambda q:None,validate_states=check,stop_requested=False,model_changed=False)
        owner=json.loads((ROOT/'docs/validation/vertical_pickup_2026_12_07/owner_captures_before.json').read_text());report={}
        try:
            with tempfile.TemporaryDirectory() as folder,patch.object(rt,'PATH',Path(folder)/'rack.json'):
                for holder,original in owner['holders'].items():
                    record=json.loads(json.dumps(original));record['model_signature']=rt.signature(root);record.update(active=True,warnings_accepted=True,planning_mode='top_vertical',vertical_span_m=rt.vertical_span(root,record),approach_above_m=.005)
                    rt.save_holder(holder,record)
                    settings=normalize_pickup(dict(holder=holder));top,bottom=poses(root,settings)
                    initial=record['snapshots']['top']['joint_radians'];q=solver.search(top,initial,'tool_axis',budget=.5,attempts=4,position_tolerance=1e-6,angle_tolerance=1e-5)
                    self.assertIsNotNone(q)
                    rejected.clear();corridor=prepare_corridor(server,q,settings)
                    reverse=axial_path(server,corridor['positions'][-1],top,settings,corridor,settings['speed_m_s'])
                    np.testing.assert_allclose(reverse.joint_trajectory.points[-1].positions,q,atol=1e-6)
                    # Partial-contact extraction follows the same verified world-Z line.
                    reverse=axial_path(server,corridor['positions'][len(corridor['positions'])//2],top,settings,corridor,settings['speed_m_s'])
                    np.testing.assert_allclose(reverse.joint_trajectory.points[-1].positions,q,atol=1e-6)
                    report[holder]=dict(geometric_continuation=True,collision_free=not bool(rejected),first_rejection=rejected[0] if rejected else None)
                    self.assertTrue(rejected,'Review this expectation if the model/fixture changes; do not silently qualify hardware')
                    print(holder,'vertical IK passes; collision gate correctly rejects',report[holder]['first_rejection']['contacts'],flush=True)
                (ROOT/'docs/validation/vertical_pickup_2026_12_07/native_collision_report.json').write_text(json.dumps(report,indent=2)+'\n')

        finally:self.node.destroy_client(client)

def load_tests(loader,tests,pattern):return unittest.TestSuite([VerticalRackSystem('test_owner_top_vertical_corridors')])
if __name__=='__main__':unittest.main()
