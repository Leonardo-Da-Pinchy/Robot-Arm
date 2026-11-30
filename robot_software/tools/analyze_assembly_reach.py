#!/usr/bin/python3
"""Finite strict-normal IK diagnostics; no ROS or motor commands.

Nine points are not collision-checked or complete-stroke qualification.
Raising the robot by h is kinematically lowering the target by h.
"""
import argparse,json,copy,time
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from pinchy_motion.ik import BoundedIK
from pinchy_motion.geometry import model_limits
from pinchy_motion.feasibility import axis_frame
from pinchy_bringup.control_contract import JOINTS
from inspect_paper_placement import inspect


def study():
    root=Path(__file__).resolve().parents[1];model=ET.parse(root/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot()
    profile=json.loads((root/'calibration/arm.json').read_text());limits=model_limits(model)
    for n in JOINTS:limits[n].update(lower=profile['joints'][n]['min_radians'],upper=profile['joints'][n]['max_radians'])
    datum=inspect();cx=datum['center_m'][0];base_z=datum['dry_run_tcp_z_m'];rows=[]
    outlines={'circle':[(cx+.05*np.cos(t),.05*np.sin(t)) for t in np.linspace(0,2*np.pi,9)],
        'square':[(cx+x,y) for x,y in [(-.05,-.05),(0,-.05),(.05,-.05),(.05,0),(.05,.05),(0,.05),(-.05,.05),(-.05,0),(-.05,-.05)]]}
    for tool in ('standard','mini'):
        m=copy.deepcopy(model)
        if tool=='mini':m.find("joint[@name='active_tcp_fixed']/parent").set('link','pen_tip_mini')
        for delta in (-.10,-.0508,-.0381,0.,.035,.0508,.10):
            for shape,points in outlines.items():
                solver=BoundedIK(m,limits);q=np.zeros(6);solved=0;reserves=[];began=time.monotonic()
                for x,y in points:
                    target=axis_frame([x,y,base_z+delta],[0,0,-1])
                    answer=solver.search(target,q,'tool_axis',budget=.8,attempts=32)
                    if answer is not None:
                        q=np.array(answer);solved+=1;reserves.append(float(np.degrees(np.minimum(q-solver.lower,solver.upper-q).min())))
                row=dict(tool=tool,shape=shape,target_height_change_m=delta,robot_raise_equivalent_m=-delta,solved_samples=solved,total_samples=9,minimum_reserve_deg=min(reserves) if reserves else None,elapsed_s=time.monotonic()-began)
                rows.append(row);print(json.dumps(row),flush=True)
    return dict(physical_motors_moved=False,collision_checked=False,continuous_path_checked=False,finite_search_failure_is_not_impossibility=True,normal='strict downward pen / upward surface normal',sample_budget_s=.8,placement=datum,results=rows)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);a=p.parse_args();a.out.write_text(json.dumps(study(),indent=2)+'\n')
