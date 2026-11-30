"""Linux hardware PWM, discovered by controller address rather than chip number.

The kernel generates every pulse. Changing the command only updates duty_cycle;
hold and normal process shutdown leave an enabled waveform running. No GPIO
bit-banging, pinmux register writes or servo-bus access occurs here.
"""
import fcntl
import os
from pathlib import Path
import time

PERIOD_NS=20_000_000
CONTROLLERS={15:'3280000.pwm',33:'32c0000.pwm'}


def discover(pin,root=Path('/sys/class/pwm')):
    if pin not in CONTROLLERS:raise ValueError('Supported Orin Nano header PWM pins are 15 and 33; default 33')
    controller=CONTROLLERS[pin]
    matches=[p for p in Path(root).glob('pwmchip*') if p.resolve().parent.parent.name==controller]
    if len(matches)!=1:raise RuntimeError(f'Expected one {controller} PWM controller; found {len(matches)}')
    if int((matches[0]/'npwm').read_text())!=1:raise RuntimeError('Unexpected PWM channel layout')
    return matches[0]


class HardwarePWM:
    def __init__(self,pin,minimum,maximum,pinmux_confirmed=False,adopt_existing=False,
                 root=Path('/sys/class/pwm'),lock_dir=Path('/tmp'),model_path=Path('/proc/device-tree/model')):
        if 'Jetson Orin Nano' not in Path(model_path).read_text():raise RuntimeError('This mapping is qualified only for the Orin Nano development header')
        if not pinmux_confirmed:raise RuntimeError('Configure pinmux with Jetson-IO and confirm it before hardware PWM commands')
        self.chip=discover(pin,root);self.channel=self.chip/'pwm0';self.minimum=minimum;self.maximum=maximum
        self.adopt_existing=adopt_existing;self.claimed=False;self.lock=None
        self.lock_path=Path(lock_dir)/f'pinchy-grabber-{CONTROLLERS[pin]}-0.lock'

    def _read(self,name):return int((self.channel/name).read_text())
    def _write(self,name,value):
        try:(self.channel/name).write_text(str(value))
        except OSError as error:raise RuntimeError(f'PWM {name}={value}: {error}') from error

    def status(self):
        if not self.channel.exists():return dict(pwm_enabled=False,pulse_us=0,frequency_hz=50,backend='hardware',controller=self.chip.resolve().parent.parent.name)
        period=self._read('period');duty=self._read('duty_cycle');enabled=bool(self._read('enable'))
        return dict(pwm_enabled=enabled,pulse_us=duty//1000,period_ns=period,
                    frequency_hz=1e9/period if period else 0,backend='hardware',controller=self.chip.resolve().parent.parent.name)

    def _claim(self):
        if self.claimed:return
        fd=os.open(self.lock_path,os.O_CREAT|os.O_RDWR|os.O_CLOEXEC|os.O_NOFOLLOW,0o600)
        self.lock=os.fdopen(fd,'r+')
        try:fcntl.flock(self.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except OSError:
            self.lock.close();self.lock=None;raise RuntimeError('Another grabber writer owns this PWM controller')
        try:
            if self.channel.exists():
                state=self.status()
                if state['pwm_enabled']:
                    if not self.adopt_existing:raise RuntimeError('PWM already enabled; explicitly adopt the existing output before changing it')
                    if state['period_ns']!=PERIOD_NS or not self.minimum<=state['pulse_us']<=self.maximum:
                        raise RuntimeError('Existing PWM is outside this servo profile; left untouched')
            else:
                (self.chip/'export').write_text('0')
                deadline=time.monotonic()+2
                while not self.channel.exists():
                    if time.monotonic()>deadline:raise RuntimeError('PWM export timed out')
                    time.sleep(.01)
            deadline=time.monotonic()+2
            while not all(os.access(self.channel/name,os.R_OK|os.W_OK) for name in ('period','duty_cycle','enable')):
                if time.monotonic()>deadline:raise PermissionError('PWM channel permissions unavailable; check gpio membership and NVIDIA udev rules')
                time.sleep(.01)
            self.claimed=True
        except Exception:
            self.close();raise

    def set_pulse(self,pulse):
        if type(pulse) is not int or not self.minimum<=pulse<=self.maximum:raise ValueError('Pulse exceeds configured operating bounds')
        self._claim();enabled=bool(self._read('enable'));period=self._read('period')
        if enabled and period!=PERIOD_NS:raise RuntimeError('PWM period changed externally; no write sent')
        if not enabled and period!=PERIOD_NS:
            # Fresh sysfs exports have period=0. Any apply (even duty=0 or
            # disable) is invalid until a nonzero period has been configured.
            # Only clear an old duty first when its existing period is valid.
            if period>0 and self._read('duty_cycle')>0:self._write('duty_cycle',0)
            self._write('period',PERIOD_NS)
        self._write('duty_cycle',pulse*1000)
        if not enabled:self._write('enable',1)
        if self._read('period')!=PERIOD_NS or self._read('duty_cycle')!=pulse*1000 or self._read('enable')!=1:
            raise RuntimeError('PWM readback differs from command; inspect output state')

    def disable(self):
        self._claim()
        if self._read('enable')!=0:self._write('enable',0)
        if self._read('enable')!=0:raise RuntimeError('PWM disable readback failed')

    def close(self):
        # Releasing process ownership is deliberately distinct from disabling
        # PWM: the current grip waveform survives server/client shutdown.
        if self.lock is not None:self.lock.close();self.lock=None
        self.claimed=False
