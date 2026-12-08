#!/usr/bin/python3
"""Standalone ADS1115 + DF9-16 reader/calibrator. Mock unless --hardware.

Manufacturer reference topology: 3.3 V -> fixed resistor -> A0 -> DF9-16 -> GND.
Voltage falls as force increases. Newtons require measured calibration points.
No ROS, GPIO outputs, arm commands or automatic force-control loop.
"""
import argparse,bisect,fcntl,json,math,os,statistics,sys,time
from pathlib import Path

RATES={8:0,16:1,32:2,64:3,128:4,250:5,475:6,860:7}
SCALES={6.144:0,4.096:1,2.048:2,1.024:3,.512:4,.256:5}


def discover_bus(root=Path('/sys/class/i2c-adapter')):
    matches=[int(p.name.split('-')[1]) for p in Path(root).glob('i2c-*') if (p/'of_node').resolve().name=='i2c@c250000']
    if len(matches)!=1:raise ValueError('Cannot uniquely map J12 pins 3/5 to c250000.i2c; specify --bus after checking this board')
    return matches[0]


class ADS1115:
    def __init__(self,bus,address=0x48,channel=0,full_scale=4.096,rate=128,clock=time.monotonic,sleep=time.sleep):
        if type(address) is not int or not 0x48<=address<=0x4b:raise ValueError('ADS1115 address must be 0x48..0x4b')
        if type(channel) is not int or channel not in range(4):raise ValueError('Single-ended channel must be 0..3')
        if full_scale not in SCALES or rate not in RATES:raise ValueError('Unsupported ADS1115 scale/data rate')
        self.bus,self.address,self.channel,self.full_scale,self.rate=bus,address,channel,full_scale,rate
        self.clock,self.sleep=clock,sleep

    def register(self,number):
        data=self.bus.read_i2c_block_data(self.address,number,2)
        if len(data)!=2:raise IOError('Short ADS1115 register read')
        return (data[0]<<8)|data[1]

    def status(self):return dict(address=hex(self.address),configuration=hex(self.register(1)),channel=self.channel,full_scale_v=self.full_scale,data_rate_sps=self.rate,identity_verified=False)

    def read(self):
        config=0x8000|((4+self.channel)<<12)|(SCALES[self.full_scale]<<9)|0x0100|(RATES[self.rate]<<5)|3
        self.bus.write_i2c_block_data(self.address,1,[config>>8,config&255])
        deadline=self.clock()+max(.1,3/self.rate)
        while not self.register(1)&0x8000:
            if self.clock()>deadline:raise TimeoutError('ADS1115 conversion did not finish; no stale conversion returned')
            self.sleep(min(.002,1/self.rate))
        raw=self.register(0);signed=raw-65536 if raw&0x8000 else raw
        return signed,signed*self.full_scale/32768


class MockADC:
    def __init__(self,full_scale=4.096):self.index=0;self.full_scale=full_scale
    def status(self):return dict(backend='mock',identity_verified=False)
    def read(self):
        voltage=2.5+.5*math.sin(self.index*.1);self.index+=1
        return round(voltage/self.full_scale*32768),voltage


def measurement(raw,voltage,excitation=3.3,resistor=10000.):
    if not all(math.isfinite(v) for v in (voltage,excitation,resistor)) or excitation<=0 or resistor<=0:raise ValueError('Finite positive excitation/resistor required')
    quality=[]
    if not -.001<=voltage<=excitation+.001:quality.append('outside_excitation_range')
    if abs(raw)>=32760:quality.append('adc_saturated')
    v=min(excitation,max(0.,voltage))
    if v>=excitation*.995:quality.append('no_load_or_open_sensor')
    if v<=excitation*.005:quality.append('high_force_or_short_circuit')
    resistance=None if excitation-v<=1e-9 else resistor*v/(excitation-v)
    return dict(raw=raw,voltage_v=voltage,resistance_ohm=resistance,quality=quality)


class ForceCalibration:
    def __init__(self,data,excitation,resistor,hardware=False):
        if not isinstance(data,dict):raise ValueError('Calibration must be an object')
        if type(excitation) not in (int,float) or not math.isfinite(excitation) or not 0<excitation<=4.096 or type(resistor) not in (int,float) or not math.isfinite(resistor) or resistor<=0:raise ValueError('Finite positive calibration circuit required')
        if type(data.get('schema_version')) is not int or data['schema_version']!=1 or data.get('sensor_model')!='DF9-16' or data.get('topology')!='pull_up':raise ValueError('Unsupported DF9-16 calibration')
        if not isinstance(data.get('mock_only'),bool):raise ValueError('Calibration must state its mock/physical source')
        if hardware and data.get('mock_only',True):raise ValueError('Mock/unidentified calibration cannot report physical force')
        if data.get('excitation_v')!=excitation or data.get('resistor_ohm')!=resistor:raise ValueError('Divider differs from the calibration circuit')
        self.source=data.get('calibration_source','measured')
        if self.source not in ('measured','manufacturer_reference'):raise ValueError('Unknown force calibration source')
        points=data.get('points',[])
        if not isinstance(points,list):raise ValueError('Calibration points must be a list')
        for p in points:
            if not isinstance(p,dict) or not all(type(p.get(k)) in (float,int) and math.isfinite(p[k]) for k in ('voltage_v','force_n')):raise ValueError('Finite voltage/force calibration points required')
            if not 0<=p['voltage_v']<=excitation or p['force_n']<0:raise ValueError('Calibration point outside circuit/force range')
        self.points=sorted(points,key=lambda p:p['voltage_v'])
        for a,b in zip(self.points,self.points[1:]):
            if b['voltage_v']<=a['voltage_v'] or b['force_n']>a['force_n']:raise ValueError('For the pull-up circuit force must not increase with voltage; use consistent loading/calibration')

    def force(self,voltage):
        if type(voltage) not in (int,float) or not math.isfinite(voltage):return None,'invalid_voltage'
        if len(self.points)<2:return None,'uncalibrated'
        if not self.points[0]['voltage_v']<=voltage<=self.points[-1]['voltage_v']:return None,'outside_calibrated_range'
        i=max(1,bisect.bisect_left([p['voltage_v'] for p in self.points],voltage));a,b=self.points[i-1:i+1]
        return a['force_n']+(b['force_n']-a['force_n'])*(voltage-a['voltage_v'])/(b['voltage_v']-a['voltage_v']),('reference_estimate' if self.source=='manufacturer_reference' else 'calibrated_estimate')


def main():
    parser=argparse.ArgumentParser(description=__doc__);sub=parser.add_subparsers(dest='command',required=True)
    for name in ('status','read','capture'):
        p=sub.add_parser(name);p.add_argument('--hardware',action='store_true');p.add_argument('--bus',type=int)
        p.add_argument('--address',type=lambda v:int(v,0),default=0x48);p.add_argument('--channel',type=int,choices=range(4),default=0)
        p.add_argument('--full-scale',type=float,choices=SCALES,default=4.096);p.add_argument('--rate',type=int,choices=RATES,default=128)
        p.add_argument('--excitation',type=float,default=3.3);p.add_argument('--resistor',type=float,default=10000.)
        p.add_argument('--calibration',type=Path)
        if name=='read':p.add_argument('--count',type=int,default=1,help='0 streams until Ctrl+C');p.add_argument('--hz',type=float,default=20.)
        if name=='capture':p.add_argument('--force-newtons',type=float,required=True);p.add_argument('--samples',type=int,default=32)
    args=parser.parse_args();bus=None;lock=None
    try:
        if not math.isfinite(args.excitation) or not 0<args.excitation<=4.096:raise ValueError('Configured excitation must be in (0,4.096] V')
        if not math.isfinite(args.resistor) or args.resistor<=0:raise ValueError('Positive measuring resistor required')
        if args.full_scale<args.excitation:raise ValueError('Selected ADC range would saturate before divider maximum')
        if not 0x48<=args.address<=0x4b:raise ValueError('ADS1115 address must be 0x48..0x4b')
        if args.calibration and not args.calibration.exists() and args.command!='capture':raise ValueError('Calibration file does not exist')
        calibration=ForceCalibration(json.loads(args.calibration.read_text()),args.excitation,args.resistor,args.hardware) if args.calibration and args.calibration.exists() else None
        if args.command=='capture' and (not args.calibration or not math.isfinite(args.force_newtons) or args.force_newtons<0 or not 2<=args.samples<=4096):raise ValueError('Capture needs --calibration, nonnegative known force and 2..4096 samples')
        if args.command=='read' and (args.count<0 or not math.isfinite(args.hz) or not 0<args.hz<=args.rate):raise ValueError('Nonnegative count and 0 < hz <= ADC sample rate required')
        if args.hardware:
            from smbus2 import SMBus
            number=discover_bus() if args.bus is None else args.bus
            fd=os.open(f'/tmp/pinchy-ads1115-{number}-{args.address:02x}.lock',os.O_CREAT|os.O_RDWR|os.O_NOFOLLOW|os.O_CLOEXEC,0o600)
            lock=os.fdopen(fd,'r+');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            bus=SMBus(number);adc=ADS1115(bus,args.address,args.channel,args.full_scale,args.rate)
        else:adc=MockADC(args.full_scale)
        if args.command=='status':print(json.dumps(dict(adc.status(),hardware=args.hardware,sensor_model='DF9-16',force_calibrated=calibration is not None and len(calibration.points)>=2 and calibration.source=='measured',force_source=calibration.source if calibration else None)))
        elif args.command=='capture':
            values=[adc.read()[1] for _ in range(args.samples)];voltage=statistics.mean(values)
            data=json.loads(args.calibration.read_text()) if args.calibration.exists() else dict(schema_version=1,sensor_model='DF9-16',topology='pull_up',excitation_v=args.excitation,resistor_ohm=args.resistor,mock_only=not args.hardware,points=[])
            if data.get('mock_only') is not (not args.hardware):raise ValueError('Cannot mix mock and physical calibration points')
            if data.get('calibration_source','measured')!='measured':raise ValueError('Capture measured loads into a new file, not a manufacturer reference curve')
            data['points'].append(dict(voltage_v=voltage,force_n=args.force_newtons,standard_deviation_v=statistics.stdev(values)))
            ForceCalibration(data,args.excitation,args.resistor,args.hardware)
            temporary=args.calibration.with_name(args.calibration.name+'.tmp');temporary.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n');temporary.replace(args.calibration)
            print(json.dumps(dict(saved=str(args.calibration),mean_voltage_v=voltage,known_force_n=args.force_newtons,hardware=args.hardware)))
        else:
            count=0
            while args.count==0 or count<args.count:
                began=time.monotonic();raw,voltage=adc.read();row=measurement(raw,voltage,args.excitation,args.resistor)
                force,state=calibration.force(voltage) if calibration else (None,'uncalibrated')
                if 'adc_saturated' in row['quality'] or 'outside_excitation_range' in row['quality']:force=None;state='invalid_electrical_reading'
                print(json.dumps(dict(row,force_n=force,force_status=state,hardware=args.hardware,sensor_model='DF9-16',time_unix=time.time()),allow_nan=False),flush=True)
                count+=1
                if args.count==0 or count<args.count:time.sleep(max(0,1/args.hz-(time.monotonic()-began)))
    except KeyboardInterrupt:return 0
    except Exception as error:print(str(error),file=sys.stderr);return 1
    finally:
        if bus is not None:bus.close()
        if lock is not None:lock.close()
    return 0


if __name__=='__main__':raise SystemExit(main())
