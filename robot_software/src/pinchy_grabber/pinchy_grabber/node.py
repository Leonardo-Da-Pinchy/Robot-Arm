"""Persistent PWM owner with typed commands and read-only ROS status."""
import json,uuid
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.qos import QoSProfile,DurabilityPolicy
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String
from pinchy_motion_interfaces.srv import GrabberCommand
from pinchy_bringup.control_contract import SAFETY_STATUS,CONTROLLER_STATE
from control_msgs.msg import JointTrajectoryControllerState
from .control import Configuration,Grabber,MockPWM,default_profile
from .pwm import HardwarePWM


class GrabberNode(Node):
    def __init__(self):
        super().__init__('pinchy_grabber')
        default=str(default_profile(get_package_share_directory('pinchy_grabber')))
        for name,value in [('hardware',False),('config_file',default),('board_pin',33),('pinmux_confirmed',False),('adopt_existing',False),('require_arm_ready',False)]:
            self.declare_parameter(name,value)
        get=lambda n:self.get_parameter(n).value
        self.hardware=get('hardware');self.require_arm_ready=get('require_arm_ready');self.safety='UNKNOWN';self.controller_at=0.;self.last_error=''
        self.session_id=uuid.uuid4().hex;self.command_sequence=0
        config=Configuration.load(get('config_file'))
        if self.hardware and config.mock_only:raise ValueError('Mock-only calibration cannot run hardware')
        backend=HardwarePWM(get('board_pin'),config.minimum,config.maximum,get('pinmux_confirmed'),get('adopt_existing')) if self.hardware else MockPWM()
        self.grabber=Grabber(backend,config,self.hardware)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher=self.create_publisher(String,'/pinchy_grabber/status',qos)
        self.create_subscription(String,SAFETY_STATUS,self.safety_changed,qos)
        self.create_subscription(JointTrajectoryControllerState,CONTROLLER_STATE,lambda m:setattr(self,'controller_at',time.monotonic()),10)
        self.create_service(GrabberCommand,'/pinchy_grabber/command',self.command)
        self.grab_timer=self.create_timer(.02,self.advance_grab,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(.25,self.publish_status)
        self.publish_status()
        self.get_logger().info('Grabber ready; no startup pulse sent. Timed Grab disables PWM automatically without opening; interrupted timed Grab also disables on shutdown.')

    def advance_grab(self):
        try:
            if self.grabber.update(ready=self.arm_ready()):self.last_error='';self.publish_status()
        except Exception as error:
            self.last_error='Grabber update: '+str(error)
            self.get_logger().error(self.last_error,throttle_duration_sec=1.)
            self.publish_status()

    def safety_changed(self,message):self.safety=message.data

    def arm_ready(self):
        return not self.require_arm_ready or (self.safety=='READY' and time.monotonic()-self.controller_at<=.5)

    def command(self,request,response):
        try:
            result=self.grabber.command(request.command,request.pulse_us,request.hardware_confirmed,self.arm_ready())
            self.command_sequence+=1
            response.success=True;self.last_error=''
            response.message=('PWM disabled explicitly.' if request.command=='disable' else
                'Current PWM retained; no output change.' if request.command=='hold' else
                f'Moving toward {result["target_pulse_us"]} us at {result["slew_us_per_second"]} us/s; '+('timed grip then PWM off.' if request.command=='grab' and result['grab_pending'] else 'PWM remains enabled at destination.') if result.get('moving') else
                f'Grab started: {result["pulse_us"]} us at 50 Hz; PWM switches off after {result["grab_pwm_seconds"]:.2f} seconds without opening.' if request.command=='grab' and result['grab_pending'] else
                f'{request.command}: {result["pulse_us"]} us at 50 Hz; PWM remains enabled until another command or explicit disable.')
        except Exception as error:
            response.success=False;response.message=str(error);self.last_error=str(error)
        try:
            state=self.grabber.status();response.state=state['state'];response.pulse_us=state['pulse_us'];response.pwm_enabled=state['pwm_enabled']
        except Exception as error:
            response.state='unknown';response.message+=' Output readback unavailable: '+str(error)
        event=dict(command=request.command,success=response.success,message=response.message,command_sequence=self.command_sequence,pwm_enabled=response.pwm_enabled,pulse_us=response.pulse_us,position_feedback_available=False)
        self.get_logger().info('GRABBER_COMMAND '+json.dumps(event))
        self.publish_status();return response

    def publish_status(self):
        try:status=self.grabber.status()
        except Exception as error:status=dict(hardware=self.hardware,state='unknown',pwm_enabled=None,pulse_us=None,error=str(error))
        status.update(server_session_id=self.session_id,command_sequence=self.command_sequence,board_pin=self.get_parameter('board_pin').value,require_arm_ready=self.require_arm_ready,
                      arm_ready=self.arm_ready(),arm_safety=self.safety,last_error=self.last_error,shutdown_policy='disable_pending_timed_grab; retain_other_pwm')
        self.publisher.publish(String(data=json.dumps(status,allow_nan=False)))


def main():
    rclpy.init();node=None
    try:
        node=GrabberNode();rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        if node is not None:
            node.grabber.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
