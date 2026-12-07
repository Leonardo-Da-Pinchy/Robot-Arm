"""Local job validation/preview; execution uses the existing guarded CLI."""
import argparse,json,sys,time
from pathlib import Path
import rclpy
from rclpy.utilities import remove_ros_args
from pinchy_motion.job_files import read
from pinchy_motion_interfaces.srv import PlanJob


def main():
    parser=argparse.ArgumentParser(description=__doc__);sub=parser.add_subparsers(dest='command',required=True)
    for name in ('check','plan'):
        p=sub.add_parser(name);p.add_argument('file',type=Path)
        if name=='plan':p.add_argument('--out',type=Path)
    args=parser.parse_args(remove_ros_args(sys.argv)[1:]);node=None
    try:
        data=read(args.file)
        if args.command=='check':print(json.dumps(dict(job_id=data['job_id'],name=data['name'],steps=len(data['steps']),waypoints=sum(len(s.get('point_set',{}).get('waypoints',[])) for s in data['steps']),valid_file=True,planned=False),indent=2));return 0
        rclpy.init();node=rclpy.create_node('pinchy_job_client');client=node.create_client(PlanJob,'/pinchy_motion/plan_job')
        if not client.wait_for_service(timeout_sec=5):raise RuntimeError('Updated job planning service unavailable; reopen planning layer')
        future=client.call_async(PlanJob.Request(job_json=json.dumps(data)));deadline=time.monotonic()+940
        while not future.done() and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
        if not future.done():raise RuntimeError('Job preview response timed out; inspect server status before retrying')
        result=future.result();summary=dict(success=result.success,message=result.message,job_id=result.job_id,plan_id=result.plan_id,duration_s=result.duration,steps=json.loads(result.steps_report_json or '[]'))
        print(json.dumps(summary,indent=2))
        if args.out:args.out.write_text(json.dumps(summary,indent=2)+'\n')
        if result.success:print('Preview in RViz, then use the job window or: ros2 run pinchy_motion pose execute '+result.plan_id+' [--hardware]')
        return 0 if result.success else 1
    except Exception as error:print(str(error),file=sys.stderr);return 1
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
