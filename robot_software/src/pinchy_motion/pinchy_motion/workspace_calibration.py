"""Joint-zero calibration from pen-tip touches on a measured table grid.

The owner's grid: 5 x 5 points, 0.1 m apart, flat on the table. Its first row is 5 in
(127 mm) in front of the back face of the base motor holder (model x = -27.16 mm), rows run
away from the robot (+x), and the middle column is on the robot centreline (y = 0).

Each touch records the COMMANDED joint angles with the pen tip on a grid point. The fit
finds the six joint-zero corrections (what the joints really are minus what the
calibration reports), plus two nuisances that are not saved: the pen's axial length error
(it changes whenever the pen is regripped) and the table height. Grid x/y are trusted as
measured (a free grid rotation would be indistinguishable from the base-pan zero).

Saving is all-or-nothing and only if every gate passes: fit residuals, leave-one-point-out
prediction, and how well each joint is pinned down. It writes new zero ticks into
calibration/arm.json (the hardware reads them every startup, so the fix is permanent),
converts the taught rack points and table plane (stored as joint angles) so they keep their
physical meaning, keeps backups of all three, and keeps the raw touches.
"""
import copy,json,math,os,shutil,tempfile,time
import xml.etree.ElementTree as ET
from datetime import datetime,timezone
from pathlib import Path
import numpy as np

from pinchy_bringup.control_contract import JOINTS

TICK=2*math.pi/4096
MOTOR_HOLDER_BACK_X_M=-0.027164643387678346   # base_motor_holder mesh, rearmost point in base_link
GRID_FIRST_ROW_X_M=MOTOR_HOLDER_BACK_X_M+5*.0254
GRID_STEP_M=.1
GRID_ROWS=GRID_COLUMNS=5
SIGMA_TOUCH_M=.001
PRIOR=dict(zero_rad=math.radians(5.),pen_length_m=.005,table_m=.03)
GATES=dict(min_touches=20,min_rows=4,min_columns=4,rms_m=.0015,max_m=.003,loo_m=.004,joint_std_deg=.45,max_zero_deg=8.,max_pen_length_m=.010)


def grid_point(row,column,table_z=0.):
    """Row 1 nearest the robot .. 5; column 1 camera side (y -0.2) .. 5 pen-rack side (y +0.2)."""
    if not (1<=row<=GRID_ROWS and 1<=column<=GRID_COLUMNS):raise ValueError('Grid points are rows 1-5, columns 1-5')
    return np.array([GRID_FIRST_ROW_X_M+GRID_STEP_M*(row-1),GRID_STEP_M*(column-3),table_z])


def label(row,column):return f'R{row}C{column}'


def parse_label(text):
    text=str(text).strip().upper().replace(' ','');found=None
    if len(text)==2 and text.isdigit():found=int(text[0]),int(text[1])
    elif len(text)==4 and text[0]=='R' and text[2]=='C' and text[1].isdigit() and text[3].isdigit():found=int(text[1]),int(text[3])
    if found is None or not (1<=found[0]<=GRID_ROWS and 1<=found[1]<=GRID_COLUMNS):raise ValueError('Name a grid point as row 1-5 and column 1-5, e.g. 23 or R2C3')
    return found


class Model:
    """Pen-tip position for joint angles plus parameters [zero corrections(6), pen length, table z]."""
    def __init__(self,root):
        from .ik import BoundedIK
        from pinchy_bringup.control_contract import model_limits
        self.solver=BoundedIK(root,model_limits(root))
    def tip(self,q,params):
        pose=self.solver.evaluate(np.asarray(q,float)+params[:6])[0]
        return pose[:3,3]+params[6]*pose[:3,2]
    def axis(self,q,params=np.zeros(8)):return self.solver.evaluate(np.asarray(q,float)+params[:6])[0][:3,2]


def _residuals(model,touches,params,table_nominal):
    rows=[]
    for t in touches:
        target=grid_point(*parse_label(t['point']),params[7])
        rows.append((model.tip(t['commanded_rad'],params)-target)/SIGMA_TOUCH_M)
    prior=np.r_[params[:6]/PRIOR['zero_rad'],params[6]/PRIOR['pen_length_m'],(params[7]-table_nominal)/PRIOR['table_m']]
    return np.r_[np.concatenate(rows),prior]


def solve(model,touches,table_nominal,start=None,iterations=30):
    """Gauss-Newton with a weak prior. Returns params, covariance (unscaled) and touch errors (m)."""
    params=np.r_[np.zeros(7),table_nominal] if start is None else np.array(start,float)
    for _ in range(iterations):
        r=_residuals(model,touches,params,table_nominal);J=np.empty((len(r),8))
        for k in range(8):
            d=np.zeros(8);d[k]=1e-7;J[:,k]=(_residuals(model,touches,params+d,table_nominal)-r)/1e-7
        step=np.linalg.lstsq(J,-r,rcond=None)[0];params=params+step
        if np.max(np.abs(step))<1e-10:break
    r=_residuals(model,touches,params,table_nominal);J=np.empty((len(r),8))
    for k in range(8):
        d=np.zeros(8);d[k]=1e-7;J[:,k]=(_residuals(model,touches,params+d,table_nominal)-r)/1e-7
    covariance=np.linalg.inv(J.T@J)
    errors=r[:3*len(touches)].reshape(-1,3)*SIGMA_TOUCH_M
    return params,covariance,errors


def quantized(params,profile):
    """Round each zero correction to whole encoder ticks; returns (params, new zero ticks)."""
    params=np.array(params,float);ticks={}
    for i,name in enumerate(JOINTS):
        j=profile['joints'][name];new=int(round(j['zero_tick']-j['direction']*params[i]/TICK))
        ticks[name]=new;params[i]=j['direction']*(j['zero_tick']-new)*TICK
    return params,ticks


def evaluate(root,touches,profile,table_nominal):
    """Fit, quantize, leave-one-point-out and gates. Returns a report dict (report['ok'] gates saving)."""
    model=Model(root)
    if not touches:raise ValueError('No touches yet')
    params,covariance,_=solve(model,touches,table_nominal)
    # Refit pen length and table with the tick-rounded zeros so the reported errors are what will be saved.
    rounded,ticks=quantized(params,profile)
    errors=np.array([model.tip(t['commanded_rad'],rounded)-grid_point(*parse_label(t['point']),rounded[7]) for t in touches])
    before=np.array([model.tip(t['commanded_rad'],np.r_[np.zeros(7),rounded[7]])-grid_point(*parse_label(t['point']),rounded[7]) for t in touches])
    distance=np.linalg.norm(errors,axis=1);rms=float(np.sqrt(np.mean(distance**2)))
    scale=max(1.,rms/SIGMA_TOUCH_M)   # inflate the covariance if the touches scatter more than 1 mm
    std=np.sqrt(np.diag(covariance))*scale
    loo={}
    for point in sorted({t['point'] for t in touches}):
        kept=[t for t in touches if t['point']!=point];left=[t for t in touches if t['point']==point]
        if len(kept)<8:continue
        p,_,_=solve(model,kept,table_nominal,start=params,iterations=12)
        loo[point]=float(max(np.linalg.norm(model.tip(t['commanded_rad'],p)-grid_point(*parse_label(point),p[7])) for t in left))
    rows={parse_label(t['point'])[0] for t in touches};columns={parse_label(t['point'])[1] for t in touches}
    problems=[]
    g=GATES
    if len(touches)<g['min_touches']:problems.append(f"only {len(touches)} touches; need at least {g['min_touches']}")
    if len(rows)<g['min_rows'] or len(columns)<g['min_columns']:problems.append(f'touches cover {len(rows)} rows and {len(columns)} columns; spread them over at least 4 of each')
    if rms>g['rms_m']:problems.append(f"fit error {rms*1000:.2f} mm RMS (limit {g['rms_m']*1000:.1f}); check the worst touches")
    if distance.max()>g['max_m']:problems.append(f"worst touch {touches[int(distance.argmax())]['point']} is {distance.max()*1000:.1f} mm off after the fit (limit {g['max_m']*1000:.0f}); redo it")
    if loo and max(loo.values())>g['loo_m']:
        worst=max(loo,key=loo.get);problems.append(f"leaving out {worst} predicts it {loo[worst]*1000:.1f} mm off (limit {g['loo_m']*1000:.0f}); the fit depends on it too much")
    for i,name in enumerate(JOINTS):
        if math.degrees(std[i])>g['joint_std_deg']:
            problems.append(f"{name} is not pinned down (±{math.degrees(std[i]):.2f}°, limit ±{g['joint_std_deg']}°): touch several points again with that joint at clearly different angles"
                            +(' (roll the wrist / tilt the pen differently)' if name in ('wrist_roll','pen_pitch','wrist_flex') else ''))
        if abs(math.degrees(rounded[i]))>g['max_zero_deg']:problems.append(f"{name} correction {math.degrees(rounded[i]):+.1f}° is implausibly large (limit {g['max_zero_deg']}°); check the grid position and touches")
    if abs(rounded[6])>g['max_pen_length_m']:problems.append(f'pen length differs from the model by {rounded[6]*1000:+.1f} mm (limit {g["max_pen_length_m"]*1000:.0f}); is the pen seated?')
    return dict(ok=not problems,problems=problems,params=rounded.tolist(),zero_ticks=ticks,std_rad=std[:6].tolist(),
        correction_deg={n:math.degrees(rounded[i]) for i,n in enumerate(JOINTS)},std_deg={n:math.degrees(std[i]) for i,n in enumerate(JOINTS)},
        pen_length_m=float(rounded[6]),table_z_m=float(rounded[7]),rms_m=rms,max_m=float(distance.max()),
        before_rms_m=float(np.sqrt(np.mean(np.linalg.norm(before,axis=1)**2))),before_max_m=float(np.linalg.norm(before,axis=1).max()),
        per_touch=[dict(point=t['point'],before_m=float(np.linalg.norm(b)),after_m=float(d)) for t,b,d in zip(touches,before,distance)],
        leave_one_out_m=loo,touches=len(touches))


# Saving -----------------------------------------------------------------------------------------

def calibration_dir():
    for parent in Path(__file__).resolve().parents:
        if (parent/'calibration/arm.json').exists():return parent/'calibration'
    raise FileNotFoundError('calibration/arm.json not found')


def new_profile(profile,report,urdf_limits):
    """arm.json content with the new zero ticks; physical tick stops unchanged, angle limits follow."""
    data=copy.deepcopy(profile)
    for i,name in enumerate(JOINTS):
        j=data['joints'][name];delta=report['params'][i];lower,upper=urdf_limits[name]
        j['zero_tick']=int(report['zero_ticks'][name])
        j['min_radians']=max(lower,j['min_radians']+delta);j['max_radians']=min(upper,j['max_radians']+delta)
        if not j['min_radians']<=0<=j['max_radians']:raise ValueError(f'{name}: the new zero would fall outside its travel limits')
        if not j['min_tick']<=j['zero_tick']<=j['max_tick']:raise ValueError(f'{name}: the new zero tick is outside the encoder stops')
        for angle in (j['min_radians'],j['max_radians']):
            if not j['min_tick']<=round(j['zero_tick']+j['direction']*angle/TICK)<=j['max_tick']:raise ValueError(f'{name}: angle and encoder limits disagree after the change')
    return data


def new_description(model_xml,profile,new):
    """The live robot description as the launch will build it from the new arm.json."""
    root=ET.fromstring(model_xml)
    control=root.find('ros2_control')
    for name in JOINTS:
        old,j=profile['joints'][name],new['joints'][name]
        limit=root.find(f"joint[@name='{name}']/limit")
        if limit.get('lower')!=str(old['min_radians']) or limit.get('upper')!=str(old['max_radians']):
            raise ValueError(f'{name}: live model limits do not match arm.json; restart the stack before calibrating')
        limit.set('lower',str(j['min_radians']));limit.set('upper',str(j['max_radians']))
        joint=control.find(f"joint[@name='{name}']") if control is not None else None
        if joint is not None:
            for param in joint.findall('param'):
                if param.get('name') in ('zero_tick','min_radians','max_radians') and param.text==str(old[param.get('name')]):param.text=str(j[param.get('name')])
    return ET.tostring(root,encoding='unicode')


def _write_json(path,data):
    with tempfile.NamedTemporaryFile('w',dir=path.parent,delete=False,suffix='.tmp') as stream:
        json.dump(data,stream,indent=2,allow_nan=False);stream.write('\n');stream.flush();os.fsync(stream.fileno());temporary=Path(stream.name)
    os.replace(temporary,path)


def convert_rack(rack,root_old,root_new,deltas,old_signature,new_signature,stamp):
    from . import rack_teaching as saved
    data=copy.deepcopy(rack);moved={}
    for holder,record in data.get('holders',{}).items():
        if record.get('model_signature')!=old_signature:moved[holder]='not converted: it was already taught for a different model';continue
        shifts=[]
        for snap in record.get('snapshots',{}).values():
            if 'joint_radians' not in snap:continue
            before=saved.sample_pose(root_old,snap)[:3,3]
            snap['joint_radians']=[float(v+d) for v,d in zip(snap['joint_radians'],deltas)]
            after=saved.sample_pose(root_new,snap)[:3,3];shifts.append(float(np.linalg.norm(after-before)))
            if 'modeled_tcp_matrix' in snap:snap['modeled_tcp_matrix']=saved.sample_pose(root_new,snap).tolist()
        record['model_signature']=new_signature
        record.setdefault('zero_calibration_migrations',[]).append(dict(at=stamp,reason='Joint zeros recalibrated from table-grid touches; joint angles converted so the same physical pose is kept',
            delta_rad=list(map(float,deltas)),previous_model_signature=old_signature,new_model_signature=new_signature,modeled_shift_m=shifts))
        moved[holder]=f'converted; its modeled position moves up to {max(shifts or [0])*1000:.1f} mm (re-check the pickup)'
    return data,moved


def convert_table(table,model_new_xml,root_old,root_new,deltas,old_signature,new_signature,stamp):
    from . import table_plane as tp
    from .geometry import forward_kinematics
    if table.get('model_signature')!=old_signature:return None,'not converted: it was already taught for a different model'
    data=copy.deepcopy(table);contact=data['contact'];offset=np.array(contact['xyz_m'])
    def point(root,q):
        T=forward_kinematics(root,q,tip=contact['frame']);return T[:3,3]+T[:3,:3]@offset
    shifts=[]
    for s in data['samples']:
        q_old=s['joint_positions_rad'];q_new={n:float(q_old[n]+deltas[i]) for i,n in enumerate(JOINTS)}
        shift=point(root_new,q_new)-point(root_old,q_old)   # keeps earlier manual height adjustments
        s['xyz_m']=(np.array(s['xyz_m'])+shift).tolist();s['joint_positions_rad']=q_new;shifts.append(shift.tolist())
    fresh=tp.profile(model_new_xml,contact,data['samples'],data['fit_tolerance_m'],data.get('fit_mode','free'),data.get('scene_role','sampled_patch'))
    data['fit']=fresh['fit'];data['model_signature']=new_signature
    data.setdefault('zero_calibration_migrations',[]).append(dict(at=stamp,reason='Joint zeros recalibrated from table-grid touches; samples converted to the same physical poses',
        delta_rad=list(map(float,deltas)),previous_model_signature=old_signature,new_model_signature=new_signature,sample_shifts_m=shifts))
    return data,f"converted; table height {table['fit']['center_m'][2]*1000:.1f} -> {data['fit']['center_m'][2]*1000:.1f} mm"


def check_with_startup(workspace,profile):
    """Run the guided startup's own profile validation on the new arm.json before writing it."""
    import importlib.util,sys
    if str(workspace/'tools') not in sys.path:sys.path.insert(0,str(workspace/'tools'))   # start_arm imports its sibling tools
    spec=importlib.util.spec_from_file_location('pinchy_start_arm_check',workspace/'tools/start_arm.py');module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module);module.validate_profile(profile)


def apply(model_xml,report,touches,folder=None):
    """Write arm.json, rack_teaching.json and table_plane.json together, with backups. Returns a summary."""
    from . import table_plane as tp
    if not report['ok']:raise ValueError('Calibration gates did not pass: '+'; '.join(report['problems']))
    folder=calibration_dir() if folder is None else Path(folder)
    arm_path,rack_path,table_path=folder/'arm.json',folder/'rack_teaching.json',folder/'table_plane.json'
    profile=json.loads(arm_path.read_text())
    root_old=ET.fromstring(model_xml)
    workspace=folder.parent
    source=ET.parse(workspace/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot()   # the limits startup validates against
    limits={n:(float(source.find(f"joint[@name='{n}']/limit").get('lower')),float(source.find(f"joint[@name='{n}']/limit").get('upper'))) for n in JOINTS}
    new=new_profile(profile,report,limits)
    check_with_startup(workspace,new)
    new_xml=new_description(model_xml,profile,new);root_new=ET.fromstring(new_xml)
    old_signature,new_signature=tp.model_signature(model_xml),tp.model_signature(new_xml)
    stamp=datetime.now(timezone.utc).isoformat();tag=time.strftime('%Y%m%dT%H%M%S')
    deltas=np.array(report['params'][:6])
    rack=json.loads(rack_path.read_text()) if rack_path.exists() else None
    table=json.loads(table_path.read_text()) if table_path.exists() else None
    rack_new,rack_note=convert_rack(rack,root_old,root_new,deltas,old_signature,new_signature,stamp) if rack else (None,{})
    table_new,table_note=convert_table(table,new_xml,root_old,root_new,deltas,old_signature,new_signature,stamp) if table else (None,'no table plane')
    backups=folder/'backups';backups.mkdir(exist_ok=True);saved_backups={}
    for path in (arm_path,rack_path,table_path):
        if path.exists():
            target=backups/f'{path.stem}-before-workspace-zero-{tag}.json';shutil.copy2(path,target);saved_backups[path.name]=str(target.relative_to(folder.parent))
    touches_path=folder/f'workspace_touches-{tag}.json'
    _write_json(touches_path,dict(format='pinchy.workspace_touches',version=1,grid=dict(first_row_x_m=GRID_FIRST_ROW_X_M,step_m=GRID_STEP_M,rows=GRID_ROWS,columns=GRID_COLUMNS,
        reference='5 in in front of the base motor holder back face; middle column on the centreline'),touches=touches,report=report))
    new.setdefault('workspace_zero_calibrations',[]).append(dict(at=stamp,touches_file=str(touches_path.relative_to(folder.parent)),touch_count=len(touches),
        previous_zero_ticks={n:profile['joints'][n]['zero_tick'] for n in JOINTS},new_zero_ticks={n:new['joints'][n]['zero_tick'] for n in JOINTS},
        correction_deg=report['correction_deg'],std_deg=report['std_deg'],rms_m=report['rms_m'],max_m=report['max_m'],before_rms_m=report['before_rms_m'],
        leave_one_out_m=report['leave_one_out_m'],pen_length_error_m=report['pen_length_m'],table_z_m=report['table_z_m'],
        previous_model_signature=old_signature,new_model_signature=new_signature,backups=saved_backups,physical_stops_unchanged=True))
    new['updated_at']=stamp
    _write_json(arm_path,new)
    if rack_new is not None:_write_json(rack_path,rack_new)
    if table_new is not None:_write_json(table_path,table_new)
    return dict(arm=str(arm_path),backups=saved_backups,touches=str(touches_path),rack=rack_note,table=table_note,new_zero_ticks={n:new['joints'][n]['zero_tick'] for n in JOINTS},
                old_zero_ticks={n:profile['joints'][n]['zero_tick'] for n in JOINTS})
