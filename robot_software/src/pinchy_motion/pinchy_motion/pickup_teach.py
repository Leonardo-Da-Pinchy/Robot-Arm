"""Read-only ROS terminal recorder for top/middle/bottom rack snapshots.

No action/service clients, publishers, serial ports, motor or peripheral writes.
"""
import argparse,copy,json,math,threading,time,xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from pinchy_bringup.control_contract import JOINTS
from . import rack_teaching as saved


def stable_capture(history,now):
    rows=[r for r in history if now-r[0]<=1.0]
    if len(rows)<5 or now-rows[-1][0]>.2 or rows[-1][0]-rows[0][0]<.7:raise ValueError('Need fresh complete joint feedback and about one second held still; wait and press Enter again')
    q=np.array([r[1] for r in rows]);spread=np.ptp(q,axis=0)
    if spread.max()>math.radians(.5):raise ValueError('Joint moved more than 0.5 degrees; hold still and capture again')
    return dict(joint_radians=q.mean(0).tolist(),joint_spread_deg=np.degrees(spread).tolist(),samples=len(rows),captured_unix=time.time())


class Recorder:
    def __init__(self,node):
        self.node=node;self.lock=threading.Lock();self.history=deque(maxlen=500);self.model=None;self.status={};self.status_at=0.
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String,'/robot_description',self.on_model,qos)
        node.create_subscription(JointState,'/joint_states',self.on_joints,20)
        node.create_subscription(String,'/pinchy_motion/status',self.on_status,qos)
    def on_model(self,msg):
        with self.lock:self.model=msg.data
    def on_status(self,msg):
        try:data=json.loads(msg.data)
        except ValueError:return
        with self.lock:self.status=data;self.status_at=time.monotonic()
    def on_joints(self,msg):
        if len(msg.name)!=len(msg.position) or len(set(msg.name))!=len(msg.name):return
        data=dict(zip(msg.name,msg.position))
        if not all(n in data and math.isfinite(data[n]) for n in JOINTS):return
        # Header time protects against replayed/old source feedback too.
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if stamp<=0 or not -.1<=self.node.get_clock().now().nanoseconds*1e-9-stamp<=.25:return
        with self.lock:self.history.append((time.monotonic(),[data[n] for n in JOINTS]))
    def capture(self,signature):
        with self.lock:
            if not self.model:raise ValueError('No live robot model')
            root=ET.fromstring(self.model)
            if saved.signature(root)!=signature:raise ValueError('Model or joint reference changed during teaching; start again')
            if time.monotonic()-self.status_at>.5:raise ValueError('Motion server status is stale; keep the normal application running')
            if self.status.get('active') or (self.status.get('job') or {}).get('state')=='executing':raise ValueError('Stop execution before taking teaching snapshots')
            safety=self.status.get('safety','')
            if safety!='READY' and not safety.startswith('FREE_DRIVE'):raise ValueError('Motion status is not ready/free drive: '+safety)
            sample=stable_capture(list(self.history),time.monotonic());sample['motion_safety']=safety
            pressure=copy.deepcopy(self.status.get('force_sensor',{}))
            sample['pressure']=pressure if pressure.get('valid') and (pressure.get('age_s') or 0)<=.15 else None
            pose=saved.sample_pose(root,sample);sample['modeled_tcp_matrix']=pose.tolist();return sample


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--holder',type=int,choices=[1,2,3],nargs='+',default=[1,2,3]);p.add_argument('--file',type=Path,default=saved.PATH);p.add_argument('--pen-tops',action='store_true',help='Capture five points down each pen, review alignment, and create TOP+20 mm hover/drop');p.add_argument('--show',action='store_true');p.add_argument('--review-existing',action='store_true',help='Review/activate saved captures without recapturing joints');args=p.parse_args(argv)
    if args.pen_tops and args.review_existing:p.error('Choose --pen-tops or --review-existing')
    if args.show:print(json.dumps(saved.read(args.file),indent=2));return
    print('Rack teaching: records only. This program never unlocks, relocks or moves the arm.\nKeep start_motion and RViz running on this ROS domain. Use their free-drive buttons to position by hand.\nUse the EMPTY gripper around a supported marker. Keep its bore aligned with the marker.\nUse the capture instructions for the selected mode below.\nHold still about one second before each Enter. q cancels; an interrupted holder is not saved.\nDo joint-zero corrections BEFORE teaching. These snapshots do not qualify pressure thresholds/stopping distance.\n')
    if args.pen_tops:print('FIVE-POINT PEN TEACH: empty gripper only. Point 1 = bore opening centered at the upper end of the supported pen. Points 2–4 = progressively farther down, keeping alignment. Point 5 = lowest allowed insertion/light contact. Never force the pen. Hover/drop will be 20 mm above Point 1; old XY tweaks are cleared on Save.\n')
    else:print('Three-point mode: Top = fully clear above marker; middle = partway inserted; bottom = light sensor contact.\n')
    rclpy.init();node=rclpy.create_node('pickup_teach');rec=Recorder(node)
    def spin():
        try:rclpy.spin(node)
        except ExternalShutdownException:pass
    thread=threading.Thread(target=spin,daemon=True);thread.start()
    try:
        end=time.monotonic()+8
        while rec.model is None and time.monotonic()<end:time.sleep(.05)
        if rec.model is None:raise ValueError('No robot_description on this domain; start the normal motion application first')
        for number in args.holder:
            holder='pen_hole_'+str(number);root=ET.fromstring(rec.model)
            if args.review_existing:
                record=copy.deepcopy(saved.read(args.file)['holders'].get(holder))
                if record is None:print('No saved captures for',holder);continue
            elif args.pen_tops:
                record=dict(active=False,model_signature=saved.signature(root),joint_order=list(JOINTS),snapshots={},hardware_qualified=False,source='manual_five_point_pen_alignment',alignment_samples=[])
                while True:
                    pending=list(range(5)) if not record['alignment_samples'] else [recapture]
                    if not record['alignment_samples']:record['alignment_samples']=[None]*5
                    for i in pending:
                        label='TOP: empty bore at pen upper end' if i==0 else 'LOWEST allowed insertion / light contact' if i==4 else 'a little farther down, bore aligned'
                        while True:
                            answer=input(f'Holder {number}, point {i+1}/5 ({label}): hold still, Enter captures; q cancels: ').strip().lower()
                            if answer=='q':return
                            try:record['alignment_samples'][i]=rec.capture(record['model_signature'])
                            except ValueError as error:print('Not captured:',error);continue
                            print('Captured point',i+1);break
                    with rec.lock:root=ET.fromstring(rec.model)
                    fit=saved.alignment_review(root,record['alignment_samples']);record['alignment_review']=fit
                    print(f"Bore line fit: RMS {fit['rms_m']*1000:.2f} mm, max {fit['max_error_m']*1000:.2f} mm; tilt {fit['tilt_deg']:.2f} deg; direction change {fit['max_direction_change_deg']:.2f} deg; worst point {fit['worst_point']}")
                    for issue in fit['warnings']:print('Review:',issue)
                    answer=input('Point number 1–5 to recapture, Enter to review/save, or q to cancel: ').strip().lower()
                    if answer=='q':return
                    if answer=='':break
                    if answer not in ('1','2','3','4','5'):print('Enter a point number 1–5.');recapture=fit['worst_point']-1
                    else:recapture=int(answer)-1
                record['snapshots']={k:copy.deepcopy(record['alignment_samples'][i]) for k,i in [('top',0),('middle',2),('bottom',4)]}
                record.update(planning_mode='top_vertical',approach_above_m=.020,world_xy_offset_m=[0.,0.],vertical_span_m=saved.vertical_span(root,record))
            else:
                record=dict(active=False,model_signature=saved.signature(root),joint_order=list(JOINTS),snapshots={},hardware_qualified=False,source='manual_joint_feedback')
                for point in ('top','middle','bottom'):
                    while True:
                        answer=input(f'Holder {number}: position at {point.upper()}, hold still, then Enter (q cancels): ').strip().lower()
                        if answer=='q':return
                        try:sample=rec.capture(record['model_signature'])
                        except ValueError as error:print('Not captured:',error);continue
                        record['snapshots'][point]=sample;v=(sample.get('pressure') or {}).get('voltage_v');print('Captured joints (degrees):',', '.join(f'{math.degrees(x):.2f}' for x in sample['joint_radians']), '| sensor:',v);break
            with rec.lock:root=ET.fromstring(rec.model)
            record['review']=saved.review(root,record);report=record['review']
            if args.pen_tops:report['warnings']=list(dict.fromkeys(report['warnings']+record['alignment_review']['warnings']))
            print(f"Travel: {report['length_m']*1000:.2f} mm | middle: {report['middle_depth_m']*1000:.2f} mm | off-axis: {report['max_lateral_error_m']*1000:.2f} mm | bottom sensor contact: {report['bottom_contact_recorded']}")
            for issue in report['warnings']:print('WARNING:',issue)
            if input('Save these five snapshots and replace this holder? [y/N]: ' if args.pen_tops else 'Save these three snapshots? [y/N]: ').strip().lower()!='y':continue
            record['active']=False
            if report['record_usable']:
                prompt='Activate as a planning candidate WITH these warnings? [y/N]: ' if report['warnings'] else 'Use this taught line for pickup planning after restarting the setup window? [y/N]: '
                record['active']=input(prompt).strip().lower()=='y'
                record['warnings_accepted']=bool(record['active'] and report['warnings'])
                if record['warnings_accepted']:record['warnings_accepted_unix']=time.time();print('Teacher warnings accepted. Runtime path/collision/force checks remain; incompatible straight paths are not silently substituted.')
            with rec.lock:
                if time.monotonic()-rec.status_at>.5 or rec.status.get('active') or (rec.status.get('job') or {}).get('state')=='executing':raise ValueError('Keep the motion server idle with fresh status before saving/activating teaching')
            saved.save_holder(holder,record,args.file);print('Saved',args.file,'| planning active:',record['active'],'| contact qualification remains pending.')
            if args.file!=saved.PATH:print('Custom output file is archival; normal pickup planning reads',saved.PATH)
    except (EOFError,KeyboardInterrupt):print('\nCancelled; completed holders already saved are retained.')
    except (ValueError,KeyError) as error:p.exit(1,str(error)+'\n')
    finally:
        if rclpy.ok():rclpy.shutdown()
        thread.join(timeout=2);node.destroy_node()
if __name__=='__main__':main()
