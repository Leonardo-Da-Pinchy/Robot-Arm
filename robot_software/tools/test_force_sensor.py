#!/usr/bin/python3
"""ADS1115 byte protocol and DF9-16 calibration, using a fake I2C bus only."""
import unittest
from force_sensor import ADS1115,ForceCalibration,measurement


class Bus:
    def __init__(self,raw=8000,busy=2):self.raw=raw;self.busy=busy;self.writes=[]
    def write_i2c_block_data(self,addr,reg,values):self.writes.append((addr,reg,values))
    def read_i2c_block_data(self,addr,reg,count):
        if reg==1:
            self.busy-=1;value=0 if self.busy>=0 else 0x8000
        else:value=self.raw
        return [value>>8,value&255]


class ForceTests(unittest.TestCase):
    def calibration(self,**changes):
        return dict(schema_version=1,sensor_model='DF9-16',topology='pull_up',excitation_v=3.3,resistor_ohm=10000.,mock_only=False,
                    points=[dict(voltage_v=3.,force_n=0.),dict(voltage_v=2.,force_n=1.),dict(voltage_v=1.,force_n=3.)],**changes)
    def test_single_shot_configuration_endian_and_signed_conversion(self):
        bus=Bus();adc=ADS1115(bus,sleep=lambda _:None);raw,v=adc.read()
        self.assertEqual(bus.writes,[(0x48,1,[0xc3,0x83])]);self.assertEqual(raw,8000);self.assertAlmostEqual(v,1.)
        self.assertEqual(ADS1115(Bus(0xffff,0),sleep=lambda _:None).read()[0],-1)
        bus=Bus();ADS1115(bus,channel=3,rate=860,sleep=lambda _:None).read();self.assertEqual(bus.writes[0][2],[0xf3,0xe3])
    def test_timeout_never_returns_a_previous_conversion(self):
        t=[0.]
        def clock():t[0]+=.03;return t[0]
        with self.assertRaises(TimeoutError):ADS1115(Bus(busy=100),clock=clock,sleep=lambda _:None).read()
    def test_manufacturer_pull_up_topology_and_diagnostic_edges(self):
        self.assertAlmostEqual(measurement(0,1.65)['resistance_ohm'],10000.)
        self.assertIsNone(measurement(0,3.3)['resistance_ohm'])
        self.assertIn('no_load_or_open_sensor',measurement(0,3.3)['quality'])
        self.assertIn('high_force_or_short_circuit',measurement(0,0.)['quality'])
        self.assertIn('outside_excitation_range',measurement(32767,4.095)['quality'])
    def test_force_requires_matching_measured_calibration_and_never_extrapolates(self):
        c=ForceCalibration(self.calibration(),3.3,10000.,True)
        self.assertAlmostEqual(c.force(2.5)[0],.5);self.assertAlmostEqual(c.force(1.5)[0],2.)
        self.assertEqual(c.force(3.2),(None,'outside_calibrated_range'))
        data=self.calibration();data['points']=[];self.assertEqual(ForceCalibration(data,3.3,10000.).force(2.)[0],None)
        data=self.calibration();data['mock_only']=True
        with self.assertRaises(ValueError):ForceCalibration(data,3.3,10000.,True)
        with self.assertRaises(ValueError):ForceCalibration(self.calibration(),3.3,4700.,True)
    def test_invalid_force_curve_is_not_accepted(self):
        for points in [[dict(voltage_v=2.,force_n=0),dict(voltage_v=3.,force_n=2)], [dict(voltage_v=2.,force_n=-1)], [dict(voltage_v=float('nan'),force_n=0)]]:
            data=self.calibration();data['points']=points
            with self.assertRaises(ValueError):ForceCalibration(data,3.3,10000.)


if __name__=='__main__':unittest.main()
