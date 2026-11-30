"""Grab/release policy with explicit pulse widths and no startup movement."""
from dataclasses import dataclass
import json
import math
from pathlib import Path
import time


def default_profile(package_share):
    """Prefer this workspace's persistent calibration; explicit overrides win."""
    share=Path(package_share)
    for directory in share.resolve().parents:
        profile=directory/'calibration/grabber.json'
        if profile.is_file() and (directory/'src/pinchy_grabber/package.xml').is_file():
            return profile
    return share/'config/grabber.json'


def integer(value,label,low,high):
    if isinstance(value,bool) or not isinstance(value,int) or not low<=value<=high:
        raise ValueError(f'{label} must be an integer in [{low}, {high}]')
    return value


@dataclass(frozen=True)
class Configuration:
    minimum: int=1000
    maximum: int=2000
    grab: int | None=None
    release: int | None=None
    mock_only: bool=False
    grab_pwm_seconds: float | None=None

    @classmethod
    def load(cls,path):
        data=json.loads(Path(path).read_text())
        allowed={'schema_version','servo_model','frequency_hz','minimum_pulse_us','maximum_pulse_us','grab_pulse_us','release_pulse_us','mock_only','grab_pwm_seconds'}
        if not isinstance(data,dict) or set(data)-allowed:raise ValueError('Unknown grabber configuration field')
        if type(data.get('schema_version')) is not int or data['schema_version']!=1:raise ValueError('Unsupported grabber schema')
        if data.get('servo_model')!='FS90':raise ValueError('This position controller requires FS90, not continuous-rotation FS90R')
        if type(data.get('frequency_hz')) is not int or data['frequency_hz']!=50:raise ValueError('FS90 profile requires 50 Hz')
        low=integer(data.get('minimum_pulse_us'),'Minimum pulse',500,2500)
        high=integer(data.get('maximum_pulse_us'),'Maximum pulse',500,2500)
        if low>=high:raise ValueError('Minimum pulse must be below maximum')
        grab=data.get('grab_pulse_us');release=data.get('release_pulse_us')
        for label,value in [('Grab pulse',grab),('Release pulse',release)]:
            if value is not None:integer(value,label,low,high)
        if grab is not None and grab==release:raise ValueError('Grab and release must use distinct calibrated pulses')
        mock=data.get('mock_only',False)
        if not isinstance(mock,bool):raise ValueError('mock_only must be boolean')
        duration=data.get('grab_pwm_seconds')
        if duration is not None and (type(duration) not in (int,float) or not math.isfinite(duration) or not 0<duration<=5):
            raise ValueError('grab_pwm_seconds must be null or a finite duration in (0,5] seconds')
        return cls(low,high,grab,release,mock,duration)


class Grabber:
    def __init__(self,backend,config,hardware=False,clock=time.monotonic):
        if hardware and config.mock_only:raise ValueError('Mock demo endpoints cannot control physical hardware')
        self.backend,self.config,self.hardware=backend,config,hardware
        self.state='unknown';self.last_command=None
        self.clock=clock;self.disable_at=None

    def status(self):
        return dict(self.backend.status(),state=self.state,hardware=self.hardware,last_command=self.last_command,
                    grab_configured=self.config.grab is not None,release_configured=self.config.release is not None,
                    minimum_pulse_us=self.config.minimum,maximum_pulse_us=self.config.maximum,
                    grab_pwm_seconds=self.config.grab_pwm_seconds,grab_pending=self.disable_at is not None,
                    grab_disable_in_s=max(0.,self.disable_at-self.clock()) if self.disable_at is not None else None,
                    position_feedback_available=False)

    def command(self,command,pulse_us=0,hardware_confirmed=False,ready=True):
        if bool(hardware_confirmed)!=self.hardware:raise ValueError('Hardware confirmation must match the running server mode')
        if command not in ('grab','release','pulse','hold','disable'):raise ValueError('Unknown grabber command')
        if command!='pulse' and pulse_us!=0:raise ValueError('pulse_us is only valid for a pulse command')
        if command in ('grab','release','pulse'):
            if not ready:raise ValueError('Arm safety interlock is not READY; existing PWM is retained')
            if command=='grab' and self.disable_at is not None:
                raise ValueError('Grab already in progress; repeated Grab cannot extend its powered interval')
            pulse=pulse_us if command=='pulse' else getattr(self.config,command)
            if pulse is None:raise ValueError(f'{command} endpoint is not calibrated; configure its pulse width first')
            integer(pulse,'Pulse width',self.config.minimum,self.config.maximum)
            self.backend.set_pulse(pulse)
            self.disable_at=self.clock()+self.config.grab_pwm_seconds if command=='grab' and self.config.grab_pwm_seconds is not None else None
            self.state=command if command!='pulse' else 'holding_pulse'
        elif command=='disable':
            self.backend.disable();self.disable_at=None;self.state='disabled'
        else:
            # A hold neither toggles the pin nor drops/restarts the waveform.
            self.backend.status()
        self.last_command=command
        return self.status()

    def update(self):
        """Server-owned completion: disable output without an opening command.

        Preserve an overdue deadline on failure so the server retries disabling.
        Hold, invalid commands and arm faults must not cancel this deadline.
        """
        if self.disable_at is None or self.clock()<self.disable_at:return False
        self.backend.disable();self.disable_at=None;self.state='grab_pwm_off'
        return True

    def close(self):
        # An interrupted timed grab must never turn into an indefinite hot hold.
        # Explicit commissioning pulses and legacy persistent profiles retain
        # the established shutdown policy.
        try:
            if self.disable_at is not None:self.backend.disable();self.disable_at=None
        finally:self.backend.close()


class MockPWM:
    def __init__(self):self.enabled=False;self.pulse=0;self.writes=[]
    def set_pulse(self,pulse):self.pulse=pulse;self.enabled=True;self.writes.append(('pulse',pulse))
    def disable(self):self.enabled=False;self.writes.append(('disable',))
    def status(self):return dict(pwm_enabled=self.enabled,pulse_us=self.pulse,frequency_hz=50,backend='mock')
    def close(self):pass
