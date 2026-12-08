"""Local job manifests: explicit ordered strokes/pen-up moves, no execution."""
import copy,json,re,math
from pathlib import Path
from . import point_sets

SPEED_FIELDS=('joint_speed_deg_s','joint_acceleration_deg_s2','tcp_min_speed_m_s','tcp_speed_m_s','tcp_acceleration_m_s2')


def label(value,default):
    value=str(value if value is not None else default)
    if not value.strip() or len(value)>160:raise ValueError('Job/step label must contain 1..160 characters')
    return value


# Raised from 16 on 2026-12-06 so a drawing part can hold up to 32 stroke+lift pairs.
# The waypoint, trajectory-sample/duration and planning-time limits are unchanged and
# still bound every job; a job exceeding any of them is rejected whole.
MAX_STEPS=64


def normalize(data,bounds=None):
    if not isinstance(data,dict) or set(data)-{'schema_version','job_id','name','steps','settings','notes'}:raise ValueError('Unknown job fields or invalid job object')
    if type(data.get('schema_version')) is not int or data['schema_version'] not in (1,2):raise ValueError('Unsupported job schema version')
    identity=data.get('job_id')
    if not isinstance(identity,str) or not re.fullmatch(r'[A-Za-z0-9_.-]{1,80}',identity):raise ValueError('Job ID needs 1..80 letters, digits, underscore, dot or hyphen')
    steps=data.get('steps')
    if not isinstance(steps,list) or not 1<=len(steps)<=MAX_STEPS:raise ValueError(f'Job requires 1..{MAX_STEPS} ordered steps')
    settings=data.get('settings',{})
    if not isinstance(settings,dict) or set(settings)-set(SPEED_FIELDS):raise ValueError('Unknown job speed setting')
    result=dict(schema_version=data['schema_version'],job_id=identity,name=label(data.get('name'),identity),settings=copy.deepcopy(settings),steps=[])
    if 'notes' in data:
        if not isinstance(data['notes'],str) or len(data['notes'])>4096:raise ValueError('Job notes must be text up to 4096 characters')
        result['notes']=data['notes']
    ids=set();total=0
    for row in steps:
        if not isinstance(row,dict) or set(row)-{'step_id','name','kind','point_set','pickup','duration_s','pressure','handling'}:raise ValueError('Job steps require inline point_set data, not paths or executable plan tokens')
        sid=row.get('step_id')
        if not isinstance(sid,str) or not re.fullmatch(r'[A-Za-z0-9_.-]{1,80}',sid) or sid in ids:raise ValueError('Each step requires a unique stable step_id')
        ids.add(sid);kind=row.get('kind','stroke')
        if kind=='pen_handling':
            if len(steps)!=1 or set(row)-{'step_id','name','kind','handling'}:raise ValueError('Interactive pen handling requires one standalone step')
            from .pen_handling import normalize as normalize_handling
            result['steps'].append(dict(step_id=sid,name=label(row.get('name'),'Pen handling'),kind=kind,handling=normalize_handling(row.get('handling'))));continue
        if kind not in ('stroke','pen_up','pickup','grab','release','wait'):raise ValueError('Unknown job operation kind')
        if kind in ('pickup','grab','release','wait'):
            allowed={'step_id','name','kind'}|({'pickup'} if kind=='pickup' else {'duration_s'} if kind=='wait' else set())
            if set(row)-allowed:raise ValueError('Unexpected fields for '+kind)
            op=dict(step_id=sid,name=label(row.get('name'),kind),kind=kind)
            if kind=='wait':
                seconds=row.get('duration_s')
                if type(seconds) not in (int,float) or not math.isfinite(seconds) or not 0<seconds<=10:raise ValueError('Wait must be in (0,10] seconds')
                op['duration_s']=seconds
            if kind=='pickup':
                from .pickup import normalize_pickup
                op['pickup']=normalize_pickup(row.get('pickup'))
            result['steps'].append(op);continue
        if set(row)-{'step_id','name','kind','point_set','pressure'}:raise ValueError('Unexpected motion operation fields')
        pressure=row.get('pressure',(row.get('point_set') or {}).get('pressure_mode','monitor'))
        if pressure not in ('monitor','supervise','regulate'):raise ValueError('Pressure mode must be monitor, supervise or regulate')
        if kind!='stroke' and pressure!='monitor':raise ValueError('Pressure supervision applies to drawing strokes')
        data=copy.deepcopy(row.get('point_set'))
        if not isinstance(data,dict):raise ValueError('Each step requires a point_set object')
        data.update(settings)
        if kind=='pen_up':data['tcp_min_speed_m_s']=0.;data['pressure_mode']='monitor'
        else:data['pressure_mode']=pressure
        data=point_sets.normalize(data,bounds)
        if data['style'] not in ('polyline','spline','spline_axis'):raise ValueError('Job steps require continuous trace point sets; visits/fixed-TCP commissioning files are not drawing strokes')
        if kind=='pen_up' and any(p['contact'] for p in data['waypoints']):raise ValueError('Pen-up steps cannot contain contact segments')
        total+=len(data['waypoints'])
        result['steps'].append(dict(step_id=sid,name=label(row.get('name'),data['name']),kind=kind,point_set=data,**({'pressure':pressure} if 'pressure' in row or pressure!='monitor' else {})))
    if total>512:raise ValueError('Job exceeds 512 input waypoints')
    if len(json.dumps(result,allow_nan=False).encode())>1_000_000:raise ValueError('Job exceeds 1 MB')
    return result


def read(path,bounds=None):
    path=Path(path)
    if path.stat().st_size>1_000_000:raise ValueError('Job exceeds 1 MB')
    data=json.loads(path.read_text())
    # File expansion occurs only in the local client; the gateway receives
    # self-contained data, so a job cannot make the server read arbitrary paths.
    if isinstance(data,dict) and isinstance(data.get('steps'),list):
        for row in data['steps']:
            if isinstance(row,dict) and 'point_file' in row:
                if 'point_set' in row:raise ValueError('Use point_file or point_set, not both')
                source=row.pop('point_file')
                if not isinstance(source,str):raise ValueError('point_file must be a local filename')
                row['point_set']=point_sets.read(path.parent/source,bounds)
    return normalize(data,bounds)


def write(path,data,bounds=None):
    data=normalize(data,bounds);path=Path(path);temporary=path.with_name(path.name+'.tmp')
    temporary.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n');temporary.replace(path)
