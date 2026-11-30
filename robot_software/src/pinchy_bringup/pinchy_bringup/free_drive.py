"""Explicit torque-off teaching handshake; the hardware adapter remains sole writer."""
import math
import time
import threading
from functools import wraps
from rclpy.task import Future
from std_srvs.srv import SetBool
from control_msgs.msg import SpeedScalingFactor
from .control_contract import hold_goal


def serialized(method):
    @wraps(method)
    def call(self,*args,**kwargs):
        with self.lock:return method(self,*args,**kwargs)
    return call


class FreeDrive:
    def __init__(self,node,hold,actual,callback_group=None):
        self.node,self.hold,self.actual=node,hold,actual
        self.lock=threading.RLock()
        self.client=node.create_client(SetBool,'/arm_safety/free_drive',callback_group=callback_group)
        self.phase='idle';self.generation=0;self.future=None
        node.create_timer(.02,self.tick,callback_group=callback_group)

    @serialized
    def request(self,enable):
        future=Future()
        if self.phase!='idle':future.set_result((False,'Free-drive transition already active'));return future
        if not self.client.service_is_ready():future.set_result((False,'Hardware free-drive service unavailable'));return future
        if self.hold.phase!='idle':future.set_result((False,'Wait for Stop / recovery to finish'));return future
        if enable and self.hold.safety!='READY':future.set_result((False,'Start free drive requires READY'));return future
        if not enable and not self.hold.safety.startswith('FREE_DRIVE'):
            future.set_result((False,'Free drive is not active'));return future
        self.future=future;self.enable=enable;self.generation+=1;self.phase='pause'
        self.deadline=time.monotonic()+10;self.stamp=self.node.get_clock().now().nanoseconds
        self.node.get_logger().info('FREE_DRIVE_PHASE '+('start: pause' if enable else 'end: pause and capture measured pose'))
        self.hold.scaling.publish(SpeedScalingFactor(factor=0.))
        return future

    @serialized
    def finish(self,success,message):
        if not success:self.hold.scaling.publish(SpeedScalingFactor(factor=0.))
        if hasattr(self,'node'):self.node.get_logger().info('FREE_DRIVE_RESULT '+str(dict(success=success,phase=self.phase,message=message)))
        self.phase='idle'
        if self.future is not None and not self.future.done():self.future.set_result((success,message))

    @serialized
    def tick(self):
        if self.phase=='idle':return
        if time.monotonic()>self.deadline:
            self.finish(False,'Free-drive handshake timed out; inspect status and support the arm. No automatic relock.');return
        if self.phase=='replace' and getattr(self,'replacement_accepted',False):
            desired=self.hold.commanded
            if time.monotonic()-self.hold.last_state<=.5 and desired is not None and len(desired)==6 and all(abs(a-b)<1e-7 for a,b in zip(desired,self.target)):
                self.pause_for_relock()
            return
        if self.phase not in ('pause','relock_pause') or not self.hold.paused or self.hold.state_stamp<self.stamp:return
        if time.monotonic()-self.hold.last_state>.5:return
        if self.phase=='relock_pause':self.driver_command();return
        if self.enable:self.driver_command();return
        positions,at=self.actual()
        if len(positions)!=6 or time.monotonic()-at>.5 or not all(math.isfinite(p) for p in positions):return
        self.target=list(positions);self.phase='replace';self.replacement_accepted=False;generation=self.generation
        self.hold.client.send_goal_async(hold_goal(self.target),feedback_callback=lambda m:self.feedback(m,generation)).add_done_callback(lambda f:self.accepted(f,generation))

    @serialized
    def accepted(self,future,generation):
        if generation!=self.generation or self.phase!='replace':return
        try:
            goal=future.result()
            if not goal.accepted:self.finish(False,'Current-pose hold rejected; torque remains off');return
            self.goal=goal
            self.node.get_logger().info('FREE_DRIVE_PHASE end: replacement accepted; let controller adopt it with hardware still torque-off')
            # The hardware remains torque-off and suppresses ALL controller
            # goals. Let JTC adopt the new hold instead of deadlocking at its
            # old interpolation start while speed scaling is zero.
            self.hold.scaling.publish(SpeedScalingFactor(factor=1.))
            self.replacement_accepted=True
            goal.get_result_async().add_done_callback(lambda f:self.replacement_result(f,generation))
        except Exception as error:self.finish(False,str(error))

    @serialized
    def feedback(self,message,generation):
        if generation!=self.generation or self.phase!='replace' or not self.replacement_accepted:return
        desired=message.feedback.desired.positions
        if len(desired)!=6 or any(abs(a-b)>1e-8 for a,b in zip(desired,self.target)):return
        self.pause_for_relock()

    @serialized
    def pause_for_relock(self):
        self.node.get_logger().info('FREE_DRIVE_PHASE end: hold reference adopted; pause again before enabling torque')
        self.phase='relock_pause';self.stamp=self.node.get_clock().now().nanoseconds
        self.hold.scaling.publish(SpeedScalingFactor(factor=0.))

    @serialized
    def replacement_result(self,future,generation):
        if generation!=self.generation or self.phase not in ('replace','relock_pause'):return
        try:
            result=future.result()
            if result.status!=4 or result.result.error_code!=0:self.finish(False,'Replacement hold failed; hardware stays torque-off')
        except Exception as error:self.finish(False,str(error))

    @serialized
    def driver_command(self):
        self.node.get_logger().info('FREE_DRIVE_PHASE '+('verify torque release' if self.enable else 'verify current-pose preload and relock'))
        self.phase='driver';generation=self.generation
        self.client.call_async(SetBool.Request(data=self.enable)).add_done_callback(lambda f:self.driver_done(f,generation))

    @serialized
    def driver_done(self,future,generation):
        if generation!=self.generation or self.phase!='driver':return
        try:
            result=future.result()
            if result.success and not self.enable:self.hold.scaling.publish(SpeedScalingFactor(factor=1.))
            self.finish(result.success,result.message)
        except Exception as error:self.finish(False,str(error))
