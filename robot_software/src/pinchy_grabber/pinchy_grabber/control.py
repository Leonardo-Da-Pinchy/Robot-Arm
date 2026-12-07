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
    slew_us_per_second: float | None=None

    @classmethod
    def load(cls,path):
        data=json.loads(Path(path).read_text())
        allowed={'schema_version','servo_model','frequency_hz','minimum_pulse_us','maximum_pulse_us','grab_pulse_us','release_pulse_us','mock_only','grab_pwm_seconds','slew_us_per_second'}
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
        slew=data.get('slew_us_per_second')
        if slew is not None and (type(slew) not in (int,float) or not math.isfinite(slew) or not 10<=slew<=10000):
            raise ValueError('slew_us_per_second must be null or finite in [10,10000]')
        return cls(low,high,grab,release,mock,duration,slew)


class Grabber:
    def __init__(self,backend,config,hardware=False,clock=time.monotonic):
        if hardware and config.mock_only:raise ValueError('Mock demo endpoints cannot control physical hardware')
        self.backend,self.config,self.hardware=backend,config,hardware
        self.state='unknown';self.last_command=None
        self.clock=clock;self.disable_at=None;self.ramp=None

    def status(self):
        return dict(self.backend.status(),state=self.state,hardware=self.hardware,last_command=self.last_command,
                    grab_configured=self.config.grab is not None,release_configured=self.config.release is not None,
                    grab_pulse_us=self.config.grab,release_pulse_us=self.config.release,
                    minimum_pulse_us=self.config.minimum,maximum_pulse_us=self.config.maximum,
                    grab_pwm_seconds=self.config.grab_pwm_seconds,grab_pending=self.disable_at is not None or bool(self.ramp and self.last_command=='grab'),
                    grab_disable_in_s=max(0.,self.disable_at-self.clock()) if self.disable_at is not None else None,
                    moving=self.ramp is not None,target_pulse_us=self.ramp['target'] if self.ramp else None,
                    slew_us_per_second=self.config.slew_us_per_second,
                    position_feedback_available=False)

    def command(self,command,pulse_us=0,hardware_confirmed=False,ready=True):
        if bool(hardware_confirmed)!=self.hardware:raise ValueError('Hardware confirmation must match the running server mode')
        if command not in ('grab','release','pulse','hold','disable'):raise ValueError('Unknown grabber command')
        if command!='pulse' and pulse_us!=0:raise ValueError('pulse_us is only valid for a pulse command')
        if command in ('grab','release','pulse'):
            if not ready:raise ValueError('Arm safety interlock is not READY; existing PWM is retained')
            if command=='grab' and (self.disable_at is not None or self.ramp and self.last_command=='grab'):
                raise ValueError('Grab already in progress; repeated Grab cannot extend its powered interval')
            pulse=pulse_us if command=='pulse' else getattr(self.config,command)
            if pulse is None:raise ValueError(f'{command} endpoint is not calibrated; configure its pulse width first')
            integer(pulse,'Pulse width',self.config.minimum,self.config.maximum)
            previous=self.backend.status().get('pulse_us')
            duration=0.
            state=command if command!='pulse' else 'holding_pulse'
            if (self.config.slew_us_per_second is not None and type(previous) is int
                    and self.config.minimum<=previous<=self.config.maximum and previous!=pulse):
                duration=abs(pulse-previous)/self.config.slew_us_per_second
                if command=='grab' and self.config.grab_pwm_seconds is not None and duration+self.config.grab_pwm_seconds>5:
                    raise ValueError('Timed Grab ramp plus hold would exceed the five-second powered interval; select a faster ramp or shorter hold')
                self.ramp=dict(value=float(previous),target=pulse,at=self.clock(),state=state)
                self.state='moving_'+command
            else:
                # No encoder feedback: an unknown first position cannot be ramped
                # reliably. An explicit first command establishes a PWM reference.
                self.backend.set_pulse(pulse);self.ramp=None;self.state=state
            self.disable_at=self.clock()+duration+self.config.grab_pwm_seconds if command=='grab' and self.config.grab_pwm_seconds is not None else None
        elif command=='disable':
            self.backend.disable();self.disable_at=None;self.ramp=None;self.state='disabled'
        else:
            # A hold neither toggles the pin nor drops/restarts the waveform.
            self.backend.status()
        self.last_command=command
        return self.status()

    def update(self,ready=True):
        """Server-owned completion: disable output without an opening command.

        Preserve an overdue deadline on failure so the server retries disabling.
        Hold, invalid commands and arm faults must not cancel this deadline.
        """
        now=self.clock()
        if self.disable_at is not None and now>=self.disable_at:
            incomplete=self.ramp is not None
            self.backend.disable();self.disable_at=None;self.ramp=None;self.state='grab_pwm_off'
            if incomplete:raise RuntimeError('Grab PWM switched off: ramp did not finish before its deadline')
            return True
        if self.ramp is None:return False
        if not ready:
            self.ramp=None;self.state='ramp_interrupted'
            raise RuntimeError('Arm interlock interrupted servo ramp; last PWM retained, timed-grab cutoff retained')
        ramp=self.ramp
        # Do not convert a delayed callback into a large catch-up jump. Keep any
        # timed-grab cutoff fixed, even if the ramp falls behind that deadline.
        elapsed=min(.05,max(0.,now-ramp['at']));ramp['at']=now
        distance=ramp['target']-ramp['value'];step=self.config.slew_us_per_second*elapsed
        value=ramp['value']+math.copysign(min(abs(distance),step),distance)
        pulse=round(value)
        if pulse!=self.backend.status().get('pulse_us'):self.backend.set_pulse(pulse)
        ramp['value']=value
        if abs(ramp['target']-value)<1e-7:
            self.state=ramp['state'];self.ramp=None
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
