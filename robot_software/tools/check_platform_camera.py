#!/usr/bin/python3
"""Brief headless camera/tracker check on a private ROS domain; never controls arm."""
import argparse,json,os,signal,subprocess,time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--hardware',action='store_true',help='Explicitly start the connected RGB camera');parser.add_argument('--seconds',type=float,default=15.);parser.add_argument('--out',type=Path,required=True);parser.add_argument('--layout',type=Path)
    args=parser.parse_args()
    if not 2<=args.seconds<=60:parser.error('seconds must be 2..60')
    args.out.mkdir(parents=True,exist_ok=True);domain=225+os.getpid()%6
    source='realsense' if args.hardware else 'synthetic'
    log=(args.out/'tracker.log').open('w');command=['ros2','run','pinchy_perception','platform_tracker','--ros-args','-p','source:='+source]
    if args.layout:command+=['-p','layout:='+str(args.layout.resolve())]
    process=subprocess.Popen(command,env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOG_DIR=str(args.out/'ros_logs')),stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init(domain_id=domain);node=rclpy.create_node('read_only_camera_check');samples=[];poses=[]
    node.create_subscription(String,'/pinchy_perception/status',lambda m:samples.append(json.loads(m.data)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(PoseStamped,'/pinchy_perception/platform_pose',lambda m:poses.append(dict(stamp_ns=m.header.stamp.sec*1_000_000_000+m.header.stamp.nanosec,frame=m.header.frame_id,xyz_m=[m.pose.position.x,m.pose.position.y,m.pose.position.z],quaternion_xyzw=[m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w])),10)
    try:
        end=time.monotonic()+args.seconds
        while time.monotonic()<end and process.poll() is None:rclpy.spin_once(node,timeout_sec=.05)
        fresh={s['sequence']:s for s in samples if s.get('sequence') is not None}
        camera_frames=[s for s in fresh.values() if s.get('metadata',{}).get('camera_serial')]
        report=dict(source=source,physical_motors_moved=False,images_saved=False,status_samples=len(samples),frames_observed=len(fresh),camera_frames=len(camera_frames),
                    platform_pose_messages=len(poses),valid_platform_frames=sum(s['tracking_valid'] for s in fresh.values()),seen_ids=sorted({i for s in samples for i in s.get('visible_ids',[])}),last_status=samples[-1] if samples else None)
        (args.out/'poses.jsonl').write_text(''.join(json.dumps(p)+'\n' for p in poses))
        (args.out/'report.json').write_text(json.dumps(report,indent=2)+'\n');(args.out/'status.jsonl').write_text(''.join(json.dumps(s)+'\n' for s in samples));print(json.dumps(report,indent=2))
        return 0 if camera_frames or (not args.hardware and fresh) else 1
    finally:
        if process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try:process.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        log.close();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':raise SystemExit(main())
