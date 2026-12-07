"""Small service-only grabber GUI; never owns GPIO or starts a PWM server."""
import argparse,json,sys,time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from pinchy_motion_interfaces.srv import GrabberCommand
from python_qt_binding.QtCore import QTimer
from python_qt_binding.QtWidgets import QApplication,QWidget,QVBoxLayout,QHBoxLayout,QLabel,QPushButton,QSpinBox


class GrabberPanel(QWidget):
    def __init__(self,node,hardware=False):
        super().__init__();self.node=node;self.hardware=hardware
        self.executor=SingleThreadedExecutor(context=node.context);self.executor.add_node(node)
        self.status={};self.status_at=0.;self.bounds_valid=False;self.pending={};self.generation=0
        self.setWindowTitle('Pinchy grabber — '+('PHYSICAL SERVO' if hardware else 'MOCK'))
        layout=QVBoxLayout(self);self.state=QLabel('Waiting for grabber server…');self.state.setWordWrap(True);layout.addWidget(self.state)
        buttons=QHBoxLayout();layout.addLayout(buttons)
        self.grab_button=QPushButton('Grab');self.release_button=QPushButton('Release');self.off_button=QPushButton('PWM Off')
        for button,command in [(self.grab_button,'grab'),(self.release_button,'release'),(self.off_button,'disable')]:
            buttons.addWidget(button);button.clicked.connect(lambda checked=False,c=command:self.command(c))
        custom=QHBoxLayout();layout.addLayout(custom);custom.addWidget(QLabel('Custom pulse:'))
        self.pulse=QSpinBox();self.pulse.setRange(1200,1800);self.pulse.setValue(1500);self.pulse.setSingleStep(10);self.pulse.setSuffix(' µs');custom.addWidget(self.pulse)
        self.apply=QPushButton('Hold pulse');self.apply.clicked.connect(lambda:self.command('pulse'));custom.addWidget(self.apply)
        note=QLabel('Grab uses the saved timed grip. Release and Hold pulse keep PWM on until PWM Off.\nEditing the pulse sends nothing. Closing this window leaves the server running.');note.setWordWrap(True);note.setMinimumHeight(80);layout.addWidget(note)
        self.message=QLabel('');self.message.setWordWrap(True);layout.addWidget(self.message)
        self.client=node.create_client(GrabberCommand,'/pinchy_grabber/command')
        self.subscription=node.create_subscription(String,'/pinchy_grabber/status',self.on_status,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.timer=QTimer(self);self.timer.timeout.connect(self.refresh);self.timer.start(40);self.setMinimumSize(480,300);self.resize(520,360);self.refresh()
    def on_status(self,message):
        try:
            data=json.loads(message.data)
            if not isinstance(data,dict) or type(data.get('hardware')) is not bool:raise ValueError('Invalid status')
            low,high=data.get('minimum_pulse_us'),data.get('maximum_pulse_us')
            self.status=data;self.status_at=time.monotonic()
            self.bounds_valid=type(low) is int and type(high) is int and 500<=low<high<=2500
            if self.bounds_valid:self.pulse.setRange(low,high)
        except (ValueError,TypeError):self.status={};self.status_at=0.
    def matching(self):return self.status.get('hardware') is self.hardware
    def ready(self):
        return (self.client.service_is_ready() and self.matching() and self.bounds_valid and time.monotonic()-self.status_at<=1.
                and (not self.status.get('require_arm_ready') or self.status.get('arm_ready') is True))
    def command(self,name):
        if name=='disable':
            if not self.client.service_is_ready() or not self.matching():return
        elif not self.ready() or self.pending:return
        if name=='grab' and (not self.status.get('grab_configured') or self.status.get('grab_pending')):return
        if name=='release' and not self.status.get('release_configured'):return
        self.generation+=1;generation=self.generation
        try:
            future=self.client.call_async(GrabberCommand.Request(command=name,pulse_us=self.pulse.value() if name=='pulse' else 0,hardware_confirmed=self.hardware))
            self.pending[future]=(time.monotonic(),generation);self.message.setText('Sending '+name+'…')
        except Exception as error:self.message.setText(str(error))
    def refresh(self):
        for _ in range(6):self.executor.spin_once(timeout_sec=0.)
        now=time.monotonic()
        for future,(began,generation) in list(self.pending.items()):
            if future.done():
                self.pending.pop(future)
                if generation==self.generation:
                    try:
                        result=future.result();self.message.setText(('' if result.success else 'Rejected: ')+result.message)
                    except Exception as error:self.message.setText(str(error))
            elif now-began>4.:
                self.pending.pop(future);future.cancel()
                if generation==self.generation:self.message.setText('Response timed out; command outcome unknown. Inspect status; PWM Off remains available.')
        ready=self.ready() and not self.pending
        self.grab_button.setEnabled(bool(ready and self.status.get('grab_configured') and not self.status.get('grab_pending')))
        self.release_button.setEnabled(bool(ready and self.status.get('release_configured')));self.apply.setEnabled(bool(ready));self.pulse.setEnabled(bool(ready))
        self.off_button.setEnabled(self.client.service_is_ready() and self.matching())
        if not self.client.service_is_ready() or now-self.status_at>1.:text='Server unavailable / status stale'
        elif not self.matching():text='Mock/hardware mode mismatch — reopen with the matching mode'
        else:
            s=self.status;enabled=s.get('pwm_enabled');wave='ON' if enabled is True else 'OFF' if enabled is False else 'UNKNOWN'
            text=f"PWM {wave} | {s.get('pulse_us','?')} µs | {s.get('state','unknown')}\nSaved bounds: {s.get('minimum_pulse_us','?')}–{s.get('maximum_pulse_us','?')} µs"
            duration=s.get('grab_pwm_seconds')
            if s.get('grab_configured'):
                behavior=f"{duration:g} s, then PWM off" if isinstance(duration,(int,float)) else 'continuous hold'
                text+=f"\nGrab: {s.get('grab_pulse_us','?')} µs | {behavior}"
            if s.get('release_configured'):text+=f"\nRelease: {s.get('release_pulse_us','?')} µs"
            if s.get('moving'):text+=f"\nMoving toward {s.get('target_pulse_us')} µs at {s.get('slew_us_per_second')} µs/s"
            if not s.get('release_configured'):text+='\nRelease endpoint needs calibration for this hand'
            if s.get('grab_pending'):text+=' | grip timer running'
            if s.get('require_arm_ready') and not s.get('arm_ready'):text+='\nArm interlock: '+s.get('arm_safety','not ready')
            if not self.bounds_valid:text+='\nServer pulse bounds unavailable; motion disabled'
            if s.get('last_error'):text+='\n'+s['last_error']
        self.state.setText(text)
    def closeEvent(self,event):
        self.timer.stop();event.accept()


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--hardware',action='store_true',help='Connect controls to the physical grabber server')
    args=parser.parse_args(remove_ros_args(sys.argv)[1:]);rclpy.init();app=QApplication([sys.argv[0]])
    node=rclpy.create_node('pinchy_grabber_panel');window=GrabberPanel(node,args.hardware);window.show()
    try:return app.exec()
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):return 0
    finally:
        window.timer.stop();window.executor.shutdown();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
