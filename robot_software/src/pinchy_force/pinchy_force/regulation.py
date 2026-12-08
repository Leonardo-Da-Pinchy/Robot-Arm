"""Offline normal-force reference controller; deliberately has no ROS/motor sink.

Used to evaluate a proposed combined controller before implementing its real-time
trajectory/IK/collision-corridor backend. Hardware samples are rejected. Positive
offset is OUTWARD along the surface normal, unlike the old tool-Z advisory.
"""
from dataclasses import dataclass
import math

from .calibration import finite


@dataclass(frozen=True)
class RegulationLimits:
    target_min_n: float
    target_max_n: float
    overload_n: float
    max_offset_m: float
    max_speed_m_s: float
    max_acceleration_m_s2: float
    gain_m_s_n: float
    deadline_s: float = .04
    max_no_contact_s: float = .3

    def __post_init__(self):
        if not all(finite(v) and v > 0 for v in vars(self).values()):
            raise ValueError('Positive finite regulation limits required')
        if not self.target_min_n < self.target_max_n < self.overload_n:
            raise ValueError('Force target and overload must be strictly ordered')
        if self.max_offset_m > .001 or self.max_speed_m_s > .001 or self.max_acceleration_m_s2 > .01 or self.deadline_s > .15:
            raise ValueError('Regulation reference exceeds the bounded experiment envelope')


class NormalReference:
    def __init__(self, limits):
        self.limits = limits
        self.state = 'idle'
        self.offset = self.velocity = self.no_contact_s = 0.
        self.session = self.calibration_id = self.sequence = None
        self.used_tokens = set()
        self.error = ''

    def start(self, token, calibration_id, sensor_session):
        if self.state != 'idle' or not all(isinstance(v, str) and v for v in (token, calibration_id, sensor_session)) or token in self.used_tokens:
            raise ValueError('Reference needs a new preview and explicit idle start')
        self.used_tokens.add(token)
        self.calibration_id, self.session = calibration_id, sensor_session
        self.state = 'acquiring'

    def stop(self, reason='Stop requested'):
        self.state, self.error, self.velocity = 'fault', reason, 0.

    def update(self, sample, dt):
        if self.state not in ('acquiring', 'drawing'):
            raise ValueError('Reference is not running; a fault never resumes automatically')
        d = self.limits
        try:
            if not finite(dt) or not 0 < dt <= d.deadline_s:
                raise ValueError('Regulation deadline missed')
            if sample.get('hardware') is not False:
                raise ValueError('Offline regulator refuses hardware samples')
            if sample.get('valid') is not True or sample.get('force_calibrated') is not True:
                raise ValueError('Fresh calibrated force required')
            if not finite(sample.get('age_s')) or not 0 <= sample['age_s'] <= d.deadline_s:
                raise ValueError('Force sample stale')
            if sample.get('session_id') != self.session or sample.get('calibration_id') != self.calibration_id:
                raise ValueError('Force session/calibration changed')
            sequence = sample.get('sequence')
            if type(sequence) is not int or sequence < 0 or (self.sequence is not None and sequence <= self.sequence):
                raise ValueError('Force sample repeated/out of order')
            force, raw = sample.get('force_n'), sample.get('raw_force_n')
            if not finite(force) or not finite(raw) or min(force, raw) < 0:
                raise ValueError('Invalid axial force estimate')
            if sample.get('state') == 'overload' or max(force, raw) >= d.overload_n:
                raise ValueError('Force overload')
            if sample.get('contact') is not True:
                self.no_contact_s += dt
                if self.no_contact_s >= d.max_no_contact_s:
                    raise ValueError('Contact acquisition/loss timeout')
            else:
                self.no_contact_s = 0.
                self.state = 'drawing'
            error = force-d.target_min_n if force < d.target_min_n else force-d.target_max_n if force > d.target_max_n else 0.
            target = max(-d.max_speed_m_s, min(d.max_speed_m_s, error*d.gain_m_s_n))
            dv = d.max_acceleration_m_s2*dt
            velocity = self.velocity+max(-dv, min(dv, target-self.velocity))
            offset = self.offset+velocity*dt
            # Retain room to brake inside the corridor rather than clipping an
            # accumulating integrator at a displacement limit.
            if abs(offset)+velocity**2/(2*d.max_acceleration_m_s2) > d.max_offset_m:
                raise ValueError('Normal correction corridor exhausted')
            self.offset, self.velocity, self.sequence = offset, velocity, sequence
            return dict(normal_offset_m=offset, normal_speed_m_s=velocity, state=self.state,
                        applied=False, backend='offline_reference')
        except ValueError as error:
            self.stop(str(error))
            raise

    def displacement(self, normal):
        if len(normal) != 3 or not all(finite(v) for v in normal) or abs(sum(v*v for v in normal)-1) > 1e-6:
            raise ValueError('Unit outward surface normal required')
        return [self.offset*v for v in normal]


def simulate(duration_s=8., dt=.02):
    """Illustrative compliant surface with 40 ms sensing delay; no robot model.

    Synthetic stiffness, gains, force curve and limits are not hardware settings.
    Tangential position follows the nominal clock, independent of correction.
    """
    if not finite(duration_s) or not 0 < duration_s <= 120 or not finite(dt) or not .001 <= dt <= .04:
        raise ValueError('Bounded simulation duration and step required')
    limits = RegulationLimits(.45, .55, 1.2, .0005, .0002, .001, .001)
    reference = NormalReference(limits)
    reference.start('simulation-preview', 'synthetic-calibration', 'synthetic-sensor')
    rows, history = [], []
    delay = max(1, round(.04/dt))
    for index in range(round(duration_s/dt)):
        at = index*dt
        disturbance = .00015*math.sin(2*math.pi*at/6)
        force = max(0., 1000*(.0005+disturbance-reference.offset))
        history.append(force)
        delayed = history[max(0, index-delay)]
        sample = dict(hardware=False, valid=True, force_calibrated=True, age_s=.04,
                      sequence=index, session_id='synthetic-sensor', calibration_id='synthetic-calibration',
                      force_n=delayed, raw_force_n=delayed, contact=delayed > .05, state='in_band')
        result = reference.update(sample, dt)
        rows.append(dict(time_s=at, tangential_position_m=.006*at, disturbance_m=disturbance,
                         actual_force_n=force, measured_force_n=delayed, **result))
    return dict(hardware_qualified=False, robot_trajectory_validated=False,
                model='Synthetic 1000 N/m spring, 40 ms delayed feedback, 6 mm/s tangential motion',
                limits=vars(limits), samples=rows,
                peak_offset_m=max(abs(r['normal_offset_m']) for r in rows),
                force_range_n=[min(r['actual_force_n'] for r in rows), max(r['actual_force_n'] for r in rows)])
