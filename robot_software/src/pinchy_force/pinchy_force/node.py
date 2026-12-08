"""Managed ADC owner; I2C/disk work runs outside ROS/controller callbacks."""
import fcntl,hashlib,json,os,queue,threading,time,uuid,signal
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String,Float64
from ament_index_python.packages import get_package_share_directory
from .adc import ADS1115,discover_bus
from .policy import PressureSignal,AxialRecommendation,profile
from .calibration import ForceMeasurement
from pinchy_motion_interfaces.msg import ForceSample


class ForceNode(Node):
    def __init__(self,**kwargs):
        super().__init__('pinchy_force',**kwargs)
        share=Path(get_package_share_directory('pinchy_force'));default=share/'config/pressure.json';measurement_config=share/'config/force_sensor.json'
        for parent in share.resolve().parents:
            if (parent/'src/pinchy_force/package.xml').is_file() and (parent/'calibration/pressure.json').is_file():
                default=parent/'calibration/pressure.json'
                if (parent/'calibration/force_sensor.json').is_file():measurement_config=parent/'calibration/force_sensor.json'
                break
        for k,v in [('hardware',False),('profile',str(default)),('calibration_config',str(measurement_config)),('bus',-1),('address',72),('channel',0),('sample_hz',50.),('log_directory',str(Path.home()/'.ros/pinchy_force'))]:self.declare_parameter(k,v)
        get=lambda k:self.get_parameter(k).value
        self.hardware=get('hardware');self.config=profile(get('profile'));self.signal=PressureSignal(self.config);self.advisory=AxialRecommendation(self.config);self.advisory_at=time.monotonic();self.record_error=''
        self.measurement=ForceMeasurement(get('calibration_config'),self.hardware)
        self.profile_id=hashlib.sha256(json.dumps(dict(pressure=self.config,measurement=self.measurement.config),sort_keys=True).encode()).hexdigest()
        self.sample_hz=get('sample_hz')
        if not 1<=self.sample_hz<=100:raise ValueError('sample_hz must be in [1,100]')
        self.latest=None;self.io_error='Waiting for acquisition';self.sequence=0;self.last_seen=-1;self.motion_context={};self.mock_voltage=3.43;self.log_drops=0
        self.session=uuid.uuid4().hex;self.stop_event=threading.Event();self.records=queue.Queue(maxsize=2000)
        folder=Path(get('log_directory')).expanduser();folder.mkdir(parents=True,exist_ok=True)
        self.log_path=folder/(time.strftime('%Y%m%dT%H%M%S')+'-'+self.session[:8]+'.jsonl')
        self.publisher=self.create_publisher(String,'/pinchy_force/status',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.control_samples=self.create_publisher(ForceSample,'/pinchy_force/sample',1)
        self.create_subscription(String,'/pinchy_motion/status',self.motion,10)
        if not self.hardware:self.create_subscription(Float64,'/pinchy_force/mock_voltage',lambda m:setattr(self,'mock_voltage',m.data),10)
        self.writer=threading.Thread(target=self.write_records,daemon=True);self.writer.start()
        self.worker=threading.Thread(target=self.acquire,args=(get('bus'),get('address'),get('channel')),daemon=True);self.worker.start()
        self.create_timer(.02,self.publish)
        self.get_logger().info('Force monitor '+('hardware' if self.hardware else 'mock')+'; recording '+str(self.log_path)+'; no motor commands')
    def motion(self,message):
        try:
            d=json.loads(message.data);self.motion_context={k:d.get(k) for k in ['job','stage','active','plan_id','current_pose_xyz_rpy_deg','current_tcp_speed_m_s','commanded_tcp_speed_m_s','joint_limits_deg','automatic_force_correction','force_control']};self.motion_context['received_monotonic']=time.monotonic()
        except (ValueError,TypeError):pass
    def acquire(self,bus_number,address,channel):
        bus=None;lock=None
        try:
            if self.hardware:
                from smbus2 import SMBus
                number=discover_bus() if bus_number<0 else bus_number
                fd=os.open(f'/tmp/pinchy-ads1115-{number}-{address:02x}.lock',os.O_CREAT|os.O_RDWR|os.O_NOFOLLOW|os.O_CLOEXEC,0o600)
                lock=os.fdopen(fd,'r+');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                bus=SMBus(number);adc=ADS1115(bus,address,channel,4.096,250)
            while not self.stop_event.is_set():
                began=time.monotonic()
                try:
                    raw,voltage=adc.read() if self.hardware else (round(self.mock_voltage/.000125),self.mock_voltage)
                    self.sequence+=1;self.latest=(self.sequence,raw,voltage,time.monotonic());self.io_error=''
                except Exception as e:self.io_error=str(e)
                self.stop_event.wait(max(0.,1/self.sample_hz-(time.monotonic()-began)))
        except Exception as e:self.io_error=str(e)
        finally:
            if bus is not None:bus.close()
            if lock is not None:lock.close()
    def publish(self):
        latest=self.latest
        if latest is not None and latest[0]!=self.last_seen:
            seq,raw,v,at=latest;self.last_seen=seq
            self.signal.update(v,seq,valid=abs(raw)<32760 and time.monotonic()-at<=self.config['stale_s'])
            self.signal.last_at=at
        row=self.signal.snapshot()
        if self.io_error:row.update(valid=False,contact=False,state='invalid',recommendation='stop',error=self.io_error)
        row.update(session_id=self.session,profile_id=self.profile_id,hardware=self.hardware,time_unix=time.time(),sample_monotonic=latest[3] if latest else None,raw=latest[1] if latest else None,log_file=str(self.log_path),log_drops=self.log_drops,nominal_excitation_v=self.measurement.config['excitation_v'],above_nominal_excitation=bool(latest and latest[2]>self.measurement.config['excitation_v']+.001),voltage_band_provisional=True,motion_active=self.motion_context.get('active',False))
        self.measurement.enrich(row)
        self.control_samples.publish(ForceSample(sequence=max(0,row['sequence']),acquired_monotonic=float(row['sample_monotonic'] or 0.),valid=row['valid'],contact=row['contact'],overload=row['state']=='overload',hardware=self.hardware,voltage=float(row['filtered_voltage_v'] or 0.),raw_voltage=float(row['voltage_v'] or 0.),session_id=self.session,profile_id=self.profile_id,calibration_id=str(row.get('calibration_id') or '')))
        if self.record_error:row.update(recording_error=self.record_error)
        now=time.monotonic();dt=now-self.advisory_at;self.advisory_at=now
        if self.motion_context.get('active') and now-self.motion_context.get('received_monotonic',0.)<1.:
            try:row['correction_advisory']=self.advisory.update(row,dt)
            except ValueError as error:row['correction_advisory']=dict(applied=False,error=str(error),suggested_tool_z_offset_m=self.advisory.offset)
        else:self.advisory=AxialRecommendation(self.config);row['correction_advisory']=dict(applied=False,suggested_tool_z_offset_m=0.)
        row['bands']=dict(baseline_v=self.config['baseline_v'],contact_below_v=self.config['baseline_v']-self.config['contact_drop_v'],target_low_v=self.config['baseline_v']-self.config['target_drop_max_v'],target_high_v=self.config['baseline_v']-self.config['target_drop_min_v'],overload_below_v=self.config['baseline_v']-self.config['overload_drop_v'])
        self.publisher.publish(String(data=json.dumps(row,allow_nan=False)))
        if latest is not None and getattr(self,'logged_sequence',None)!=latest[0]:
            self.logged_sequence=latest[0]
            try:self.records.put_nowait(dict(row,motion=self.motion_context))
            except queue.Full:self.log_drops+=1
    def write_records(self):
        try:
            with self.log_path.open('x') as f:
                while not self.stop_event.is_set() or not self.records.empty():
                    try:row=self.records.get(timeout=.1)
                    except queue.Empty:continue
                    f.write(json.dumps(row,allow_nan=False)+'\n');f.flush()
        except Exception as e:self.record_error='Force recording failed: '+str(e)
    def close(self):self.stop_event.set();self.worker.join(timeout=1.);self.writer.join(timeout=1.)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=None
    try:
        node=ForceNode()
        for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:node.stop_event.set())
        while rclpy.ok() and not node.stop_event.is_set():rclpy.spin_once(node,timeout_sec=.05)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        if node:node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
