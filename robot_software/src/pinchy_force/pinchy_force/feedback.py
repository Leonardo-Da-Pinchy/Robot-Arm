"""Conservative sensor age at consumers on the same Jetson monotonic clock."""
import copy
import math


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def sensor_identity(sample):
    for key in ('session_id', 'profile_id'):
        if not isinstance(sample.get(key), str) or not sample[key]:
            raise ValueError('Force monitor session/profile identity required')
    calibration = sample.get('calibration_id')
    if calibration is not None and (not isinstance(calibration, str) or not calibration):
        raise ValueError('Invalid force calibration identity')
    return {key: sample.get(key) for key in ('session_id', 'profile_id', 'calibration_id', 'hardware')}


def fresh_sample(sample, received_at, hardware, now, stale_s=.15):
    data = copy.deepcopy(sample) if isinstance(sample, dict) else {}
    reported, acquired = data.get('age_s'), data.get('sample_monotonic')
    elapsed = now-received_at
    valid = (number(reported) and reported >= 0 and number(acquired) and 0 <= now-acquired
             and number(received_at) and received_at > 0 and elapsed >= 0)
    # Source age plus local residence, not max(age, residence), prevents extending
    # an almost-stale measurement's useful life after receipt.
    age = max(reported+elapsed, now-acquired) if valid else None
    valid = (valid and age <= stale_s and data.get('hardware') is hardware
             and data.get('valid') is True and type(data.get('sequence')) is int
             and data['sequence'] >= 0 and isinstance(data.get('session_id'), str)
             and bool(data['session_id']))
    data.update(valid=valid, age_s=age)
    if not valid:
        data.update(contact=False, state='invalid', recommendation='stop', force_n=None,
                    raw_force_n=None, force_calibrated=False,force_estimated=False, force_band_state=None, force_recommendation=None)
    return data


def status_text(sample):
    voltage = sample.get('filtered_voltage_v')
    force = sample.get('force_n')
    text = f'{voltage:.3f} V | ' if number(voltage) else ''
    if sample.get('valid') and (sample.get('force_calibrated') or sample.get('force_estimated')) and number(force):
        text += (f'~{force:.3f} N (2 kg reference) | ' if sample.get('force_source')=='manufacturer_reference' else f'{force:.3f} N axial estimate | ')
    else:
        text += 'force unavailable | '
    return ('Pressure: '+text+str(sample.get('force_band_state') or sample.get('state', 'unavailable'))
            +' | '+str(sample.get('force_recommendation') or sample.get('recommendation', 'stop'))
            +' along pen Z; automatic correction inactive')
