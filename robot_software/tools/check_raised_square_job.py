#!/usr/bin/python3
"""Plan the complete four-side/four-lift square on an isolated raised-robot mock.

This is a hypothetical analysis, never an execution or physical-placement change.
"""
import argparse,json,time
from pathlib import Path
from pinchy_motion.job_files import read
from pinchy_motion_interfaces.srv import PlanJob
from analyze_motion_feasibility import MockChecks,ROOT


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);p.add_argument('--scene',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    checks=MockChecks(a.out,ROOT/'calibration/arm.json',scene=a.scene)
    client=checks.node.create_client(PlanJob,'/pinchy_motion/plan_job');report=dict(physical_motors_moved=False,executed=False,robot_raise_m=.0381)
    try:
        job=read(ROOT/'docs/validation/feasibility/tabletop_paper_2026_11_24/retired_examples/02_requested_tabletop_square.json');job['job_id']='analysis-raised-square-38mm'
        for step in job['steps']:
            for point in step['point_set']['waypoints']:point['xyz'][2]-=.0381
        (a.out/'job.json').write_text(json.dumps(job,indent=2)+'\n')
        if not client.wait_for_service(timeout_sec=10):raise RuntimeError('PlanJob unavailable')
        began=time.monotonic();future=client.call_async(PlanJob.Request(job_json=json.dumps(job)));update=began+20
        while not future.done() and time.monotonic()-began<940:
            checks.rclpy.spin_once(checks.node,timeout_sec=.1)
            if time.monotonic()>update:print(json.dumps(dict(elapsed_s=round(time.monotonic()-began),job=checks.status.get('job'),stage=checks.status.get('stage'))),flush=True);update+=20
        if not future.done():raise TimeoutError('Preview timeout')
        result=future.result();report.update(success=result.success,message=result.message,duration_s=result.duration,elapsed_s=time.monotonic()-began,steps=json.loads(result.steps_report_json or '[]'))
        print(json.dumps(report),flush=True)
    finally:
        (a.out/'report.json').write_text(json.dumps(report,indent=2)+'\n');checks.close()


if __name__=='__main__':main()
