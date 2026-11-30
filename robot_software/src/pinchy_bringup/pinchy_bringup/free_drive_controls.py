"""Shared explicit free-drive controls; sends requests, never motor writes."""
import json,time
from python_qt_binding.QtWidgets import QWidget,QHBoxLayout,QPushButton,QLabel,QMessageBox
from std_srvs.srv import SetBool
from std_msgs.msg import String
from rclpy.qos import QoSProfile,DurabilityPolicy


class FreeDriveControls(QWidget):
    def __init__(self,node,hardware,blocked=lambda:False,invalidate=lambda:None,parent=None):
        super().__init__(parent);self.hardware=hardware;self.blocked=blocked;self.invalidate=invalidate
        self.status={};self.at=0.;self.pending=None;self.pending_at=0.;self.message=''
        layout=QHBoxLayout(self);layout.setContentsMargins(0,0,0,0)
        self.start_button=QPushButton('Start free drive');self.end_button=QPushButton('End free drive');self.label=QLabel('Free drive: waiting for server');self.label.setWordWrap(True)
        for widget in (self.start_button,self.end_button,self.label):layout.addWidget(widget)
        self.start_button.clicked.connect(self.confirm_start);self.end_button.clicked.connect(lambda:self.command(False))
        self.client=node.create_client(SetBool,'/pinchy_motion/free_drive')
        self.subscription=node.create_subscription(String,'/pinchy_motion/status',self.on_status,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.refresh()
    def on_status(self,message):
        try:self.status=json.loads(message.data);self.at=time.monotonic()
        except (ValueError,TypeError):self.status={};self.at=0.
    def confirm_start(self):
        if QMessageBox.question(self,'Start free drive','Support the arm before continuing. All six motors will release torque; the arm can fall under gravity. Keep it supported until End free drive confirms it is holding.',QMessageBox.Yes|QMessageBox.No,QMessageBox.No)==QMessageBox.Yes:self.command(True)
    def command(self,enable):
        if self.pending is not None or self.blocked() or not self.client.service_is_ready():return
        self.invalidate();self.message='';self.pending_at=time.monotonic()
        self.pending=self.client.call_async(SetBool.Request(data=enable));self.pending.add_done_callback(self.completed)
    def completed(self,future):
        if self.pending is not future:return
        self.pending=None
        try:self.message=future.result().message
        except Exception as error:self.message=str(error)
    def refresh(self):
        if self.pending is not None and time.monotonic()-self.pending_at>13.:
            self.pending=None;self.message='Response timed out; inspect arm status. No automatic relock.'
        fresh=time.monotonic()-self.at<=1.
        available=self.hardware and fresh and self.status.get('hardware') is True and self.client.service_is_ready() and self.pending is None and not self.blocked()
        free=self.status.get('safety','').startswith('FREE_DRIVE')
        self.start_button.setEnabled(available and self.status.get('safety')=='READY' and not self.status.get('active',False))
        self.end_button.setEnabled(available and free)
        text='Free drive: support arm; torque off' if free else 'Free drive: inactive'
        if self.status.get('safety','').startswith('FREE_DRIVE_FAULT:'):text+='\n'+self.status['safety']
        if not self.hardware:text='Free drive requires hardware/PTY adapter'
        elif not fresh or not self.client.service_is_ready():text='Free drive: server unavailable'
        elif self.pending is not None:text='Free drive: '+self.status.get('free_drive_phase','changing mode')+'; keep arm supported'
        if self.message:text+='\n'+self.message
        self.label.setText(text)
