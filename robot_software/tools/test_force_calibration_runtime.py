#!/usr/bin/python3
"""Measured-force reporting, stationary capture and consumer freshness contracts."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

from pinchy_force.adc import ForceCalibration
from pinchy_force.calibration import CaptureWindow, ForceMeasurement, append_capture, read_calibration, review
from pinchy_force.feedback import fresh_sample, status_text


def curve(mock=True):
    return dict(schema_version=1, sensor_model='DF9-16', topology='pull_up', excitation_v=3.3,
                resistor_ohm=10000., mock_only=mock, assembly_id='test-holder', direction='loading',
                points=[dict(voltage_v=3.2, force_n=0.), dict(voltage_v=2.8, force_n=.5), dict(voltage_v=2., force_n=1.5)])


def sample(**changes):
    data = dict(hardware=False, valid=True, age_s=.01, sample_monotonic=9.99, session_id='sensor', profile_id='profile',
                sequence=1, raw=22400, voltage_v=2.8, filtered_voltage_v=2.8, state='in_band', contact=True,
                recommendation='hold', motion_active=False)
    data.update(changes)
    return data


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name)/'measured.json';self.path.write_text(json.dumps(curve()))
        self.settings = self.path.with_name('force_sensor.json')
        self.config = dict(schema_version=1, calibration_file='measured.json', assembly_id='test-holder',
                           excitation_v=3.3, resistor_ohm=10000., force_limits_n=None)

    def measurement(self, hardware=False):
        self.settings.write_text(json.dumps(self.config))
        return ForceMeasurement(self.settings, hardware)

    def test_calibrated_axial_force_is_available_without_qualifying_hardware(self):
        row = self.measurement().enrich(sample())
        self.assertAlmostEqual(row['force_n'], .5);self.assertTrue(row['force_calibrated'])
        self.assertEqual(row['force_scope'], 'axial_load_estimate');self.assertEqual(len(row['calibration_id']), 64)
        self.assertFalse(review(curve())['hardware_qualified'])
        self.assertIn('0.500 N axial estimate', status_text(row))

    def test_calibration_identity_changes_with_file_content(self):
        first = self.measurement().curve.identity
        self.path.write_text(json.dumps(curve(), indent=2))
        self.assertNotEqual(first, self.measurement().curve.identity)

    def test_bad_circuit_assembly_partial_curve_and_mock_hardware_fail_closed(self):
        for key, value in [('assembly_id', 'other'), ('resistor_ohm', 4700.), ('excitation_v', 3.1)]:
            original = self.config[key];self.config[key] = value
            with self.assertRaises(ValueError):self.measurement()
            self.config[key] = original
        with self.assertRaises(ValueError):self.measurement(hardware=True)
        d = curve();d['points'] = d['points'][:1];self.path.write_text(json.dumps(d))
        with self.assertRaises(ValueError):self.measurement()

    def test_stale_electrical_and_out_of_calibration_do_not_report_force(self):
        m = self.measurement()
        for changes in [dict(valid=False), dict(raw=32767), dict(voltage_v=3.4), dict(voltage_v=0.),
                        dict(voltage_v=1.8), dict(filtered_voltage_v=3.25), dict(voltage_v=float('nan'))]:
            result = m.enrich(sample(**changes))
            self.assertIsNone(result['force_n']);self.assertFalse(result['force_calibrated'])

    def test_raw_overload_bypasses_filtered_force_and_voltage_protections_remain(self):
        self.config['force_limits_n'] = dict(contact=.1, target_min=.4, target_max=.6, overload=1.)
        m = self.measurement()
        row = m.enrich(sample(voltage_v=2.2, filtered_voltage_v=2.8))
        self.assertEqual(row['state'], 'overload');self.assertEqual(row['recommendation'], 'stop')
        self.assertEqual(m.enrich(sample(state='overload', recommendation='stop'))['state'], 'overload')
        row = m.enrich(sample(voltage_v=1.8))
        self.assertFalse(row['valid']);self.assertEqual(row['recommendation'], 'stop')

    def test_force_bands_require_full_measured_range(self):
        for limits in [dict(contact=.1,target_min=.4,target_max=.6,overload=2.),
                       dict(contact=.1,target_min=.6,target_max=.4,overload=1.)]:
            self.config['force_limits_n'] = limits
            with self.assertRaises(ValueError):self.measurement()
        self.config['calibration_file'] = ''
        with self.assertRaises(ValueError):self.measurement()

    def test_unconfigured_calibration_keeps_voltage_only_mode(self):
        self.config['calibration_file'] = '';self.config['assembly_id'] = ''
        row = self.measurement().enrich(sample())
        self.assertTrue(row['valid']);self.assertIsNone(row['force_n']);self.assertEqual(row['force_status'], 'uncalibrated')

    def test_owner_accepted_341_reference_is_supported_by_capture_and_runtime(self):
        self.config.update(calibration_file='',assembly_id='',excitation_v=3.41)
        self.assertEqual(self.measurement().config['excitation_v'],3.41)
        window=CaptureWindow(False,count=2,excitation=3.41)
        window.add(sample(sequence=1,voltage_v=3.41,raw=27280))
        self.assertTrue(window.add(sample(sequence=2,voltage_v=3.41,raw=27280)))
        self.assertAlmostEqual(window.point(0.)['voltage_v'],3.41)
        with self.assertRaises(ValueError):CaptureWindow(False,excitation=4.2)

    def test_interpolator_rejects_nonfinite_inputs(self):
        c = ForceCalibration(curve(), 3.3, 10000.)
        for value in [True, float('nan'), float('inf'), '2.8']:
            self.assertEqual(c.force(value), (None, 'invalid_voltage'))

    def test_reference_curve_reports_estimates_without_claiming_measured_calibration(self):
        root=Path(__file__).resolve().parents[1]
        self.config.update(calibration_file=str(root/'calibration/df9_16_2kg_reference.json'),assembly_id='df9-16-2kg-provisional',excitation_v=3.41)
        m=self.measurement(hardware=True)
        a=m.enrich(sample(hardware=True,voltage_v=3.414,filtered_voltage_v=3.414))
        self.assertTrue(a['valid']);self.assertTrue(a['force_estimated']);self.assertFalse(a['force_calibrated']);self.assertEqual(a['force_n'],0.)
        self.assertEqual(a['force_status'],'reference_estimate');self.assertIn('reference',status_text(a))
        forces=[]
        for v in (3.2,2.8,2.4,2.0,1.5):
            row=m.enrich(sample(hardware=True,voltage_v=v,filtered_voltage_v=v));self.assertTrue(row['force_estimated']);forces.append(row['force_n'])
        self.assertEqual(forces,sorted(forces))
        self.assertFalse(m.enrich(sample(hardware=True,voltage_v=.1,filtered_voltage_v=.1))['force_estimated'])
        self.assertFalse(m.enrich(sample(hardware=True,valid=False))['force_estimated'])

    def test_stationary_capture_distinct_samples_atomic_save_and_backup(self):
        window = CaptureWindow(False, count=3)
        self.assertFalse(window.add(sample()))
        self.assertFalse(window.add(sample()))  # repeated publication is not a conversion
        window.add(sample(sequence=2, voltage_v=2.801))
        self.assertTrue(window.add(sample(sequence=3, voltage_v=2.799)))
        point = window.point(.5);path = self.path.with_name('new.json')
        kwargs = dict(excitation=3.3,resistor=10000.,hardware=False,context='test-holder')
        append_capture(path, point, **kwargs)
        append_capture(path, dict(point, voltage_v=3.2, force_n=0.), **kwargs)
        self.assertEqual(len(list(path.parent.glob('new.json.*.bak'))), 1)
        data = json.loads(path.read_text());self.assertEqual(len(data['points']), 2)
        self.assertTrue(review(data)['runtime_loadable'])
        saved = path.read_bytes()
        with self.assertRaises(ValueError):append_capture(path, point, **kwargs)
        self.assertEqual(path.read_bytes(), saved)
        with self.assertRaises(ValueError):append_capture(path, dict(point, voltage_v=2.6, force_n=.8), **dict(kwargs, hardware=True))

    def test_capture_rejects_motion_outage_bad_mode_restart_and_noise(self):
        for change in [dict(motion_active=True),dict(valid=False),dict(age_s=.2),dict(age_s=float('nan')),
                       dict(hardware=True),dict(voltage_v=3.43),dict(raw=32767),dict(sequence=True)]:
            with self.assertRaises(ValueError):CaptureWindow(False, 2).add(sample(**change))
        w = CaptureWindow(False, 2);w.add(sample())
        with self.assertRaises(ValueError):w.add(sample(sequence=2, session_id='restarted'))
        w = CaptureWindow(False, 2);w.add(sample());w.add(sample(sequence=2, voltage_v=2.9))
        with self.assertRaisesRegex(ValueError, 'unstable'):w.point(.5)


class FreshnessTests(unittest.TestCase):
    def test_source_age_and_local_residence_add_instead_of_extending_deadline(self):
        self.assertFalse(fresh_sample(sample(age_s=.10, sample_monotonic=9.90), 10., False, 10.06)['valid'])
        self.assertTrue(fresh_sample(sample(), 10., False, 10.02)['valid'])

    def test_latched_old_or_future_source_and_malformed_age_are_invalid(self):
        for change in [dict(sample_monotonic=1.),dict(sample_monotonic=20.),dict(age_s='0'),dict(age_s=True),
                       dict(age_s=float('nan')),dict(age_s=-.1),dict(sequence=True),dict(session_id=''),dict(hardware=True)]:
            row = fresh_sample(sample(force_n=.5, force_calibrated=True, **change), 10., False, 10.)
            self.assertFalse(row['valid']);self.assertFalse(row['contact']);self.assertIsNone(row['force_n'])


if __name__ == '__main__':unittest.main()
