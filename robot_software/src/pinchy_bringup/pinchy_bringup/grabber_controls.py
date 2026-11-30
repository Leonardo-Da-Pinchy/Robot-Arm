"""Auxiliary grabber buttons sharing a window's existing ROS node/executor.

Only sends typed commands to the single PWM server; no pin or arm writes.
"""
import json,time
from python_qt_binding.QtWidgets import QWidget,QHBoxLayout,QPushButton,QLabel
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String
from pinchy_motion_interfaces.srv import GrabberCommand


class GrabberControls(QWidget):
    def __init__(self,node,hardware,blocked=lambda:False,parent=None):
        super().__init__(parent);self.node=node;self.hardware=hardware;self.blocked=blocked
        self.status={};self.status_at=0.;self.pending=None;self.pending_at=0.;self.last_message=''
        layout=QHBoxLayout(self);layout.setContentsMargins(0,0,0,0)
        self.grab_button=QPushButton('Grab pen');self.release_button=QPushButton('Release pen');self.label=QLabel('Grabber: waiting for server')
        self.label.setWordWrap(True)
        for w in (self.grab_button,self.release_button,self.label):layout.addWidget(w)
        self.grab_button.clicked.connect(lambda:self.command('grab'));self.release_button.clicked.connect(lambda:self.command('release'))
        self.client=node.create_client(GrabberCommand,'/pinchy_grabber/command')
        self.subscription=node.create_subscription(String,'/pinchy_grabber/status',self.on_status,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.refresh()
    def on_status(self,message):
        try:
            status=json.loads(message.data)
            if not isinstance(status,dict):raise ValueError('Invalid grabber status')
            self.status=status;self.status_at=time.monotonic()
        except (ValueError,TypeError):self.status={};self.status_at=0.
    def grabbing(self):return bool(self.status.get('grab_pending')) or self.pending is not None
    def available(self):
        return (self.client.service_is_ready() and time.monotonic()-self.status_at<=1.
                and self.status.get('hardware') is self.hardware and not self.blocked())
    def command(self,name):
        if not self.available() or self.pending is not None:return
        if not self.status.get(name+'_configured'):return
        if name=='grab' and self.status.get('grab_pending'):return
        self.last_message='';self.pending_at=time.monotonic()
        try:
            self.pending=self.client.call_async(GrabberCommand.Request(command=name,hardware_confirmed=self.hardware))
            self.pending.add_done_callback(self.completed)
        except Exception as error:self.pending=None;self.last_message=str(error)
        self.refresh()
    def completed(self,future):
        if self.pending is not future:return
        self.pending=None
        try:self.last_message=future.result().message
        except Exception as error:self.last_message=str(error)
    def refresh(self):
        if self.pending is not None and time.monotonic()-self.pending_at>4.:
            pending=self.pending;self.pending=None;pending.cancel();self.last_message='Grabber response timed out; inspect status before another command.'
        ready=self.available() and self.pending is None
        self.grab_button.setEnabled(ready and self.status.get('grab_configured',False) and not self.status.get('grab_pending',False))
        self.release_button.setEnabled(ready and self.status.get('release_configured',False))
        if not self.client.service_is_ready() or time.monotonic()-self.status_at>1.:
            text='Grabber: server unavailable'
        elif self.status.get('hardware') is not self.hardware:text='Grabber: mock/hardware mode mismatch'
        elif self.status.get('grab_pending'):text='Grabber: closing; PWM switches off automatically'
        elif self.status.get('state')=='grab_pwm_off':text='Grabber: grip command complete; PWM off'
        elif self.status.get('pwm_enabled'):text='Grabber: PWM on'
        else:text='Grabber: PWM off'
        if self.last_message:text+='\n'+self.last_message
        self.label.setText(text)
