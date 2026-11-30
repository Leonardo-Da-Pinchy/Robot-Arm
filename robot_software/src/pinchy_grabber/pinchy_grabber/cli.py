"""One-shot grab/release/pulse clients; the server owns sustained PWM."""
import argparse,json,sys,time
import rclpy
from rclpy.utilities import remove_ros_args
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String
from pinchy_motion_interfaces.srv import GrabberCommand


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command',choices=['status','grab','release','hold','disable','pulse'])
    parser.add_argument('pulse_us',nargs='?',type=int)
    parser.add_argument('--hardware',action='store_true',help='Explicitly confirm a command to the physical PWM server')
    args=parser.parse_args(remove_ros_args(sys.argv)[1:])
    if (args.command=='pulse')!=(args.pulse_us is not None):parser.error('Only pulse requires an explicit pulse width in microseconds')
    if args.pulse_us is not None and not 500<=args.pulse_us<=2500:parser.error('Pulse must be in [500,2500] us, and within the server operating bounds')
    rclpy.init();node=rclpy.create_node('pinchy_grabber_client');code=0
    try:
        if args.command=='status':
            rows=[];node.create_subscription(String,'/pinchy_grabber/status',lambda m:rows.append(json.loads(m.data)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            deadline=time.monotonic()+4
            while not rows and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
            if not rows:raise RuntimeError('No grabber server status; start grabber.launch.py first')
            print(json.dumps(rows[-1],indent=2))
        else:
            client=node.create_client(GrabberCommand,'/pinchy_grabber/command')
            if not client.wait_for_service(timeout_sec=4):raise RuntimeError('Grabber server unavailable')
            future=client.call_async(GrabberCommand.Request(command=args.command,pulse_us=args.pulse_us or 0,hardware_confirmed=args.hardware))
            rclpy.spin_until_future_complete(node,future,timeout_sec=5)
            if not future.done():raise RuntimeError('Command response timed out; output state is unknown—inspect status before retrying')
            result=future.result();print(json.dumps(dict(success=result.success,message=result.message,state=result.state,pulse_us=result.pulse_us,pwm_enabled=result.pwm_enabled),indent=2))
            code=0 if result.success else 1
    except Exception as error:print(str(error),file=sys.stderr);code=1
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return code
