#!/usr/bin/python3
"""Calculate fixed rack joints once using read-only MoveIt collision queries.

No motion actions, PWM commands, serial or ADC access. --save writes only the
planning pose cache; it does not qualify installed hardware/force calibration.
"""
import argparse,json,math,time,os
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
import rclpy
from rclpy.qos import QoSProfile
from moveit_msgs.srv import GetStateValidity
from moveit_msgs.msg import RobotState
from sensor_msgs.msg import JointState
from pinchy_bringup.control_contract import JOINTS,model_limits
from pinchy_motion.ik import BoundedIK
from pinchy_motion.pickup import poses,normalize_pickup
from pinchy_motion.rack_insertion import prepare_corridor
from pinchy_motion.geometry import forward_kinematics
from pinchy_motion.pickup_transit import ROOT,defaults,joint_line

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--model',type=Path,required=True);p.add_argument('--save',action='store_true');p.add_argument('--report',type=Path,default=Path('/tmp/pinchy-rack-pose-cache-report.json'));args=p.parse_args()
    model=args.model.read_text();limits=model_limits(model);solver=BoundedIK(model,limits);stage=np.radians(defaults()['staging_joint_deg']).tolist()
    import xml.etree.ElementTree as ET
    root=ET.fromstring(model);rclpy.init();node=rclpy.create_node('rack_cache_readonly_setup');client=node.create_client(GetStateValidity,'/check_state_validity',qos_profile=QoSProfile(depth=128))
    if not client.wait_for_service(timeout_sec=4):raise RuntimeError('Collision service unavailable')
    def query(q):return GetStateValidity.Request(robot_state=RobotState(joint_state=JointState(name=list(JOINTS),position=list(map(float,q)))),group_name='arm')
    def check(states,*unused):
        states=list(states)
        for i in range(0,len(states),4):
            futures=[client.call_async(query(q)) for q in states[i:i+4]];deadline=time.monotonic()+4
            while not all(f.done() for f in futures) and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.002)
            for f in futures:
                if not f.done():raise RuntimeError('Read-only collision query timed out')
                if not f.result().valid:raise ValueError('Collision on joint transfer')
    def bounds(q):
        if any(not limits[n]['lower']<=v<=limits[n]['upper'] for n,v in zip(JOINTS,q)):raise ValueError('Joint bounds')
    def valid_state(q):bounds(q);check([q])
    server=NS(root=root,ik_solver=solver,limits=limits,valid=valid_state,validate_states=check,stop_requested=False,model_changed=False);records={};report={}
    try:
        for holder in ('pen_hole_1','pen_hole_2','pen_hole_3'):
            for purpose in ('approach','drop'):
                target=poses(root,dict(holder=holder))[0] if purpose=='approach' else forward_kinematics(root,dict.fromkeys(JOINTS,0.),holder)
                if purpose=='drop':target[:3,3]-=target[:3,2]*defaults().get('drop_height_m',.03)
                excluded=[];began=time.monotonic();last=None;found=None
                def valid(q):
                    if any(np.linalg.norm(np.array(q)-old)<.12 for old in excluded):return False
                    try:check([q]);return True
                    except ValueError:return False
                for attempt in range(8):
                    seed=stage if attempt==0 else solver.lower+solver.global_seeds[attempt*5]*(solver.upper-solver.lower)
                    q=solver.search(target,seed,'tool_axis',valid=valid,budget=2.,attempts=48,position_tolerance=1e-6,angle_tolerance=1e-5)
                    if q is None:continue
                    excluded.append(np.asarray(q))
                    try:
                        corridor=prepare_corridor(server,q,normalize_pickup(dict(holder=holder))) if purpose=='approach' else None
                        joint_line(server,stage,q);joint_line(server,q,stage)
                    except ValueError as error:last=str(error);continue
                    found=q;records[holder+'/'+purpose]=dict(joint_deg=np.degrees(q).tolist(),target_xyz_m=target[:3,3].tolist(),target_axis=target[:3,2].tolist(),physical_pose_verified=False)
                    if corridor is not None:records[holder+'/'+purpose]['insertion_corridor']=corridor
                    break
                report[holder+'/'+purpose]=dict(found=found is not None,setup_seconds=time.monotonic()-began,candidates=len(excluded),last_rejection=last)
                print(holder+'/'+purpose,report[holder+'/'+purpose],flush=True)
        if args.save:
            path=ROOT/'calibration/pickup_transit.json';raw=path.read_bytes();config=json.loads(raw);config.setdefault('rack_joint_poses',{}).update(records)
            backup=ROOT/'calibration/backups'/('pickup-transit-before-rack-cache-'+str(time.time_ns())+'.json');backup.parent.mkdir(exist_ok=True);backup.write_bytes(raw)
            temporary=path.with_suffix('.tmp');temporary.write_text(json.dumps(config,indent=2,allow_nan=False)+'\n');os.replace(temporary,path)
        args.report.write_text(json.dumps(report,indent=2)+'\n')
    finally:node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
