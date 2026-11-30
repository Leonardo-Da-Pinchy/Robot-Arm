#!/usr/bin/python3
"""Plan-only mock raised-robot experiment; original examples stay unchanged."""
import argparse,json,time
from pathlib import Path
import yaml,numpy as np
from pinchy_motion.point_sets import read
from pinchy_motion.geometry import model_limits
from analyze_motion_feasibility import MockChecks,ROOT
from qualify_nominal_paths import request_for,call_plan


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--robot-raise-mm',type=float,default=38.1);p.add_argument('--out',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    shift=a.robot_raise_mm/1000
    if not 0<=shift<=.15:raise ValueError('Analysis raise must be within 0–150 mm')
    scene=yaml.safe_load((ROOT/'src/pinchy_moveit_config/config/tabletop_paper_dry_run.yaml').read_text())
    for obj in scene['objects']:obj['center'][2]-=shift
    scene['description']='Hypothetical robot riser: table and paper lowered in base coordinates. Actual riser geometry unqualified.'
    path=a.out/'scene.yaml';path.write_text(yaml.safe_dump(scene));checks=MockChecks(a.out,ROOT/'calibration/arm.json',scene=path)
    report=dict(robot_raise_m=shift,physical_motors_moved=False,executed=False,original_targets_modified=False,cases=[])
    try:
        report['zero_collision_free']=checks.valid(np.zeros(6));limits=model_limits(checks.models[-1])
        for name in ('09_tabletop_circle_100mm.json','10_tabletop_square_1a_side.json'):
            directory='src/pinchy_motion/examples/point_sets' if name.startswith('09_') else 'docs/validation/feasibility/tabletop_paper_2026_11_24/retired_examples'
            data=read(ROOT/directory/name)
            for point in data['waypoints']:point['xyz'][2]-=shift
            (a.out/name).write_text(json.dumps(data,indent=2)+'\n');began=time.monotonic()
            result=call_plan(checks,request_for(data,limits))
            report['cases'].append(dict(file=name,success=result.success,message=result.message,elapsed_s=time.monotonic()-began,duration_s=result.duration))
            print(json.dumps(report['cases'][-1]),flush=True);(a.out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    finally:
        checks.close();(a.out/'report.json').write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':main()
