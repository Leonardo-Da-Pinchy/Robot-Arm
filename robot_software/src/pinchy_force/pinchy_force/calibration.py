"""Measured axial-load calibration shared by the ROS monitor and capture tool.

Files contain observations, never permission to move or a force qualification.
The installed assembly identifier binds sensor, pen, preload and divider setup.
"""
import hashlib
import fcntl
import json
import math
import os
from pathlib import Path
import statistics
import tempfile
import time

from .adc import ForceCalibration, measurement


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def read_calibration(path, excitation, resistor, hardware, context):
    raw = Path(path).read_bytes()
    data = json.loads(raw)
    if not isinstance(data, dict) or not context or data.get('assembly_id') != context:
        raise ValueError('Calibration assembly_id must match the installed calibration_context')
    curve = ForceCalibration(data, excitation, resistor, hardware)
    if len(curve.points) < 2 or len({p['force_n'] for p in curve.points}) < 2:
        raise ValueError('At least two distinct measured loads are required')
    tolerance=data.get('rest_tolerance_v',0.)
    if not finite(tolerance) or not 0<=tolerance<=.05 or (tolerance and curve.source!='manufacturer_reference'):
        raise ValueError('Rest tolerance is bounded and only permitted for a reference estimate')
    return CalibratedForce(curve, hashlib.sha256(raw).hexdigest(), context, excitation, resistor, tolerance)


class CalibratedForce:
    def __init__(self, curve, identity, context, excitation, resistor, rest_tolerance=0.):
        self.curve, self.identity, self.context = curve, identity, context
        self.excitation, self.resistor = excitation, resistor
        self.rest_tolerance=rest_tolerance

    def estimate(self, sample):
        result = dict(force_n=None, raw_force_n=None, force_calibrated=False,force_estimated=False,force_source=self.curve.source,
                      force_status='invalid_sensor', calibration_id=self.identity,
                      calibration_context=self.context, force_scope='axial_load_estimate')
        if sample.get('valid') is not True:
            return result
        raw, voltage, filtered = sample.get('raw'), sample.get('voltage_v'), sample.get('filtered_voltage_v')
        if type(raw) is not int or not finite(voltage) or not finite(filtered):
            return result
        if self.curve.source=='manufacturer_reference':
            # Accepted resting reference may fluctuate slightly. This explicit
            # reference-only zero band never changes installed measured curves.
            for value in (voltage,filtered):
                if value>self.excitation+self.rest_tolerance:
                    result['force_status']='outside_reference_range';return result
            if abs(voltage-self.excitation)<=self.rest_tolerance:voltage=self.excitation
            if abs(filtered-self.excitation)<=self.rest_tolerance:filtered=self.excitation
        electrical = measurement(raw, voltage, self.excitation, self.resistor)
        if any(q in electrical['quality'] for q in ('adc_saturated', 'outside_excitation_range', 'high_force_or_short_circuit')):
            result['force_status'] = 'invalid_electrical_reading'
            return result
        force, state = self.curve.force(filtered)
        raw_force, raw_state = self.curve.force(voltage)
        # Filtering cannot turn a raw out-of-calibration sample into measured force.
        if raw_state not in ('calibrated_estimate','reference_estimate'):
            force, state = None, raw_state
        result.update(force_n=force, raw_force_n=raw_force, force_status=state,
                      force_calibrated=force is not None and self.curve.source=='measured',
                      force_estimated=force is not None)
        return result


class CaptureWindow:
    """Collect distinct fresh samples from one monitor; no I2C or arm access."""
    def __init__(self, hardware, count=64, max_stddev=.02, max_span=.10, excitation=3.3):
        if type(hardware) is not bool or type(count) is not int or not 2 <= count <= 4096:
            raise ValueError('Capture needs a mode and 2..4096 samples')
        if not finite(max_stddev) or not 0 < max_stddev <= .1 or not finite(max_span) or not 0 < max_span <= .5:
            raise ValueError('Explicit bounded stability tolerances required')
        self.hardware, self.count = hardware, count
        if not finite(excitation) or not 0 < excitation <= 4.096:
            raise ValueError('Configured excitation must be in (0,4.096] V')
        self.excitation = excitation
        self.max_stddev, self.max_span = max_stddev, max_span
        self.values, self.key, self.session, self.profile_id = [], None, None, None

    def add(self, sample):
        if len(self.values) >= self.count:
            return True
        if not isinstance(sample, dict) or sample.get('hardware') is not self.hardware:
            raise ValueError('Capture sensor mode mismatch')
        if sample.get('valid') is not True or not finite(sample.get('age_s')) or not 0 <= sample['age_s'] <= .15:
            raise ValueError('Capture requires fresh valid ADC samples')
        if sample.get('motion_active') is True:
            raise ValueError('Stop motion before capturing a known stationary load')
        session, sequence = sample.get('session_id'), sample.get('sequence')
        profile_id = sample.get('profile_id')
        if not isinstance(session, str) or not session or type(sequence) is not int or sequence < 0 or not isinstance(profile_id, str) or not profile_id:
            raise ValueError('Capture requires sample/session/profile identity')
        if self.session is not None and (session != self.session or profile_id != self.profile_id):
            raise ValueError('Monitor session/profile changed during capture')
        if self.key is not None and sequence <= self.key:
            if sequence == self.key:
                return False
            raise ValueError('ADC sequence moved backwards')
        voltage = sample.get('voltage_v')
        if not finite(voltage) or not 0 < voltage <= self.excitation or type(sample.get('raw')) is not int or abs(sample['raw']) >= 32760:
            raise ValueError('Capture voltage is invalid/saturated')
        self.session, self.profile_id, self.key = session, profile_id, sequence
        self.values.append(float(voltage))
        return len(self.values) == self.count

    def point(self, force):
        if not finite(force) or force < 0 or len(self.values) != self.count:
            raise ValueError('Complete sample window and known nonnegative force required')
        deviation, span = statistics.stdev(self.values), max(self.values)-min(self.values)
        if deviation > self.max_stddev or span > self.max_span:
            raise ValueError('Known-load sample window is unstable; settle and recapture')
        return dict(voltage_v=statistics.mean(self.values), force_n=force,
                    standard_deviation_v=deviation, peak_to_peak_v=span, samples=len(self.values),
                    minimum_voltage_v=min(self.values), maximum_voltage_v=max(self.values),
                    session_id=self.session, profile_id=self.profile_id, captured_unix=time.time())


def append_capture(path, point, *, excitation, resistor, hardware, context, direction='loading'):
    """Validate before an atomic write; preserve the previous file as a backup."""
    path = Path(path).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    fd = os.open(str(path)+'.lock', os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW | os.O_CLOEXEC, 0o600)
    with os.fdopen(fd, 'r+') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        return _append_capture(path, point, excitation, resistor, hardware, context, direction)


def _append_capture(path, point, excitation, resistor, hardware, context, direction):
    if not isinstance(context, str) or not context.strip() or direction not in ('loading', 'unloading'):
        raise ValueError('Assembly ID and loading/unloading direction required')
    before = path.read_bytes() if path.exists() else None
    data = json.loads(before) if before is not None else dict(
        schema_version=1, sensor_model='DF9-16', topology='pull_up', excitation_v=excitation,
        resistor_ohm=resistor, mock_only=not hardware, assembly_id=context, direction=direction, points=[])
    if data.get('assembly_id') != context or data.get('mock_only') is not (not hardware) or data.get('direction') != direction:
        raise ValueError('Cannot mix assemblies, modes or loading/unloading curves')
    if data.get('calibration_source','measured')!='measured':
        raise ValueError('Capture measured loads into a new file, not a manufacturer reference curve')
    # Validate both the previous file and the proposed addition against this circuit.
    ForceCalibration(data, excitation, resistor, hardware)
    data['points'].append(point)
    ForceCalibration(data, excitation, resistor, hardware)
    payload = (json.dumps(data, indent=2, allow_nan=False)+'\n').encode()
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix='.'+path.name+'.', dir=path.parent)
    try:
        with os.fdopen(fd, 'wb') as stream:
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        # Do not overwrite a concurrent capture or manual edit.
        if (path.read_bytes() if path.exists() else None) != before:
            raise ValueError('Calibration changed during capture; retry after review')
        if before is not None:
            backup = path.with_name(path.name+'.'+str(time.time_ns())+'.bak')
            with backup.open('xb') as stream:
                stream.write(before)
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)
    return data


def review(data):
    if not isinstance(data, dict):
        raise ValueError('Calibration must be an object')
    curve = ForceCalibration(data, data.get('excitation_v'), data.get('resistor_ohm'))
    points = curve.points
    return dict(points=len(points), mock_only=data['mock_only'], assembly_id=data.get('assembly_id'),calibration_source=curve.source,
                estimated_only=curve.source=='manufacturer_reference',
                direction=data.get('direction'), runtime_loadable=len({p['force_n'] for p in points}) >= 2 and bool(data.get('assembly_id')),
                voltage_range_v=[points[0]['voltage_v'], points[-1]['voltage_v']] if points else None,
                force_range_n=[min(p['force_n'] for p in points), max(p['force_n'] for p in points)] if points else None,
                includes_zero=any(p['force_n'] == 0 for p in points),
                distinct_loads=len({p['force_n'] for p in points}), hardware_qualified=False,
                limitations='Axial estimate only; independently measure hysteresis, drift, orientation, travel and stopping latency.')


class ForceMeasurement:
    """Optional calibrated reporting and force-domain overload supervision.

    Voltage protections remain independent. This class cannot enable motion.
    """
    def __init__(self, path, hardware):
        path = Path(path)
        self.config = json.loads(path.read_text())
        d = self.config
        fields = {'schema_version', 'calibration_file', 'assembly_id', 'excitation_v', 'resistor_ohm', 'force_limits_n'}
        if not isinstance(d, dict) or set(d) != fields or type(d['schema_version']) is not int or d['schema_version'] != 1:
            raise ValueError('Invalid force measurement configuration')
        if not finite(d['excitation_v']) or not 0 < d['excitation_v'] <= 4.096 or not finite(d['resistor_ohm']) or d['resistor_ohm'] <= 0:
            raise ValueError('Configured reference must fit the 4.096 V ADC range; positive resistor required')
        if not isinstance(d['assembly_id'], str) or not isinstance(d['calibration_file'], str):
            raise ValueError('Assembly ID and calibration file must be strings')
        self.curve = None
        if d['calibration_file']:
            source = Path(d['calibration_file']).expanduser()
            if not source.is_absolute():
                source = path.parent/source
            self.curve = read_calibration(source, d['excitation_v'], d['resistor_ohm'], hardware, d['assembly_id'])
        self.limits = d['force_limits_n']
        if self.limits is not None:
            limits = self.limits
            if not isinstance(limits, dict) or set(limits) != {'contact', 'target_min', 'target_max', 'overload'} or not all(finite(v) for v in limits.values()):
                raise ValueError('Four finite measured force limits required')
            if not 0 < limits['contact'] < limits['target_min'] < limits['target_max'] < limits['overload']:
                raise ValueError('Force limits must be strictly ordered')
            if self.curve is None or self.curve.curve.source!='measured':
                raise ValueError('Force supervision requires measured calibration')
            forces = [p['force_n'] for p in self.curve.curve.points]
            if min(forces) > 0 or max(forces) < limits['overload']:
                raise ValueError('Calibration must cover zero through the overload threshold')

    def enrich(self, sample):
        if self.curve:
            sample.update(self.curve.estimate(sample))
        else:
            sample.update(force_n=None, raw_force_n=None, force_calibrated=False,force_estimated=False,force_source=None,
                          force_status='uncalibrated', calibration_id=None, calibration_context=None,
                          force_scope='axial_load_estimate')
        sample['force_limits_n'] = self.limits
        sample['force_band_state'] = None
        sample['force_recommendation'] = None
        if self.limits is not None:
            if not sample['force_calibrated']:
                sample.update(valid=False, contact=False, state='invalid', recommendation='stop',
                              error='Calibrated force supervision unavailable: '+sample['force_status'])
            else:
                force = sample['force_n']
                limits = self.limits
                band = ('overload' if max(force, sample['raw_force_n']) >= limits['overload'] else
                        'no_contact' if force < limits['contact'] else
                        'too_light' if force < limits['target_min'] else
                        'too_heavy' if force > limits['target_max'] else 'in_band')
                sample['force_band_state'] = band
                sample['force_recommendation'] = ('stop' if band == 'overload' or sample.get('state') == 'overload' else
                                                   'closer' if band in ('no_contact', 'too_light') else
                                                   'further' if band == 'too_heavy' else 'hold')
                if band == 'overload':
                    sample.update(state='overload', recommendation='stop')
        return sample
