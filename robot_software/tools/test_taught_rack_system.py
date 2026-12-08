#!/usr/bin/python3
"""Taught joint guides through native MoveIt/FCL, isolated mock stack only."""
import json,tempfile,unittest,xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
from test_jobs_system import JobSystem
from pinchy_motion import rack_teaching as rt
from pinchy_motion.pickup import normalize_pickup
from pinchy_motion.pickup_transit import ROOT,defaults
from pinchy_motion.rack_insertion import prepare_corridor
from pinchy_motion.ik import BoundedIK
from pinchy_bringup.control_contract import JOINTS,model_limits
from migrate_table_for_2026_12_02 import calibrated
from moveit_msgs.srv import GetStateValidity
from moveit_msgs.msg import RobotState
from sensor_msgs.msg import JointState

class TaughtRackSystem(JobSystem):
    def test_all_three_taught_lines_full_depth_with_native_collisions(self):
        model=calibrated((ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text(),json.loads((ROOT/'calibration/arm.json').read_text()));root=ET.fromstring(model);limits=model_limits(model);solver=BoundedIK(root,limits);client=self.node.create_client(GetStateValidity,'/check_state_validity');self.assertTrue(client.wait_for_service(timeout_sec=8))
        def check(states,*unused):
            states=list(states)
            for i in range(0,len(states),4):
                futures=[client.call_async(GetStateValidity.Request(group_name='arm',robot_state=RobotState(joint_state=JointState(name=list(JOINTS),position=list(map(float,q)))))) for q in states[i:i+4]]
                for f in futures:
                    response=self.wait(f,8)
                    if not response.valid:raise ValueError('Native collision on taught insertion')
        server=NS(root=root,ik_solver=solver,limits=limits,valid=lambda q:check([q]),validate_states=check,stop_requested=False,model_changed=False)
        try:
            with tempfile.TemporaryDirectory() as folder,patch.object(rt,'PATH',Path(folder)/'rack.json'):
                for holder in ('pen_hole_1','pen_hole_2','pen_hole_3'):
                    old=defaults()['rack_joint_poses'][holder+'/approach']['insertion_corridor'];record=dict(active=True,hardware_qualified=False,model_signature=rt.signature(root),snapshots={k:dict(joint_radians=old['positions'][i]) for k,i in zip(('top','middle','bottom'),(0,len(old['positions'])//2,-1))});record['review']=rt.review(root,record);rt.save_holder(holder,record)
                    settings=normalize_pickup(dict(holder=holder));path=prepare_corridor(server,record['snapshots']['top']['joint_radians'],settings);self.assertAlmostEqual(path['distances'][-1],.06,places=5);print(holder,'full taught corridor passed native FCL',flush=True)
        finally:self.node.destroy_client(client)

def load_tests(loader,tests,pattern):return unittest.TestSuite([TaughtRackSystem('test_all_three_taught_lines_full_depth_with_native_collisions')])
if __name__=='__main__':unittest.main()
