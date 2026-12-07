#!/usr/bin/python3
"""Read-only job preview benchmark on a private calibrated mock. Never executes."""
import argparse,json,os,time
from pathlib import Path
from rclpy.serialization import serialize_message
from pinchy_motion_interfaces.srv import PlanJob
from analyze_motion_feasibility import MockChecks,ROOT


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--job',type=Path,default=ROOT/'src/pinchy_jobs/examples/03_front_cylinder_circle_60mm.json')
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--rviz',action='store_true',help='Include the normal RViz workload on the private mock')
    args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    # Never load the owner's physical table profile into a synthetic mock model.
    os.environ['PINCHY_TABLE_PLANE_CONFIG']=str(args.out/'unused_mock_table.json')
    checks=MockChecks(args.out,ROOT/'calibration/arm.json',rviz=args.rviz)
    try:
        client=checks.node.create_client(PlanJob,'/pinchy_motion/plan_job')
        if not client.wait_for_service(timeout_sec=10):raise RuntimeError('Job service unavailable')
        started=time.monotonic();future=client.call_async(PlanJob.Request(job_json=args.job.read_text()));next_update=started+15
        while not future.done() and checks.rclpy.ok() and time.monotonic()-started<940:
            checks.rclpy.spin_once(checks.node,timeout_sec=.05)
            if time.monotonic()>next_update:
                print(json.dumps(dict(elapsed_s=time.monotonic()-started,progress=checks.status.get('planning_progress'))),flush=True);next_update+=15
        if not future.done():raise TimeoutError('Job benchmark timeout')
        response=future.result()
        report=dict(success=response.success,message=response.message,elapsed_s=time.monotonic()-started,duration_s=response.duration,
                    points=len(response.trajectory.joint_trajectory.points),rviz=args.rviz,physical_motors_moved=False,executed=False)
        (args.out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        (args.out/'trajectory.cdr').write_bytes(serialize_message(response.trajectory))
        (args.out/'model.urdf').write_text(checks.models[-1])
        print(json.dumps(report),flush=True)
        return 0 if response.success else 1
    finally:checks.close()


if __name__=='__main__':raise SystemExit(main())
