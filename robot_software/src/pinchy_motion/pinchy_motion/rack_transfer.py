"""Small deterministic joint transfers; cached rack endpoints, no OMPL search.

All cached angles are rechecked against current FK, limits and collision scene.
The cache is a planning convenience, never a hardware qualification.
"""
import json,os,time
import numpy as np
from .pickup_transit import ROOT,defaults,joint_line,staging,note_joint_validation
from .geometry import sampled_positions
from .paths import concatenate

def endpoint_matches(server,q,target):
    try:
        server.valid(q);actual=server.ik_solver.evaluate(q)[0]
        return np.linalg.norm(actual[:3,3]-target[:3,3])<=.0002 and np.linalg.norm(actual[:3,2]-target[:3,2])<=.002
    except (ValueError,RuntimeError):return False

def cache_stamp(server):
    from .rack_teaching import signature,revision
    return dict(model_signature=signature(server.root),rack_teaching_revision=revision())

def cache_compatible(server,record):
    return all(record.get(k)==v for k,v in cache_stamp(server).items())


def remember(server,key,q,target,corridor=None):
    record=dict(joint_deg=np.degrees(q).tolist(),target_xyz_m=target[:3,3].tolist(),target_axis=target[:3,2].tolist(),physical_pose_verified=False,**cache_stamp(server))
    if corridor is not None:record['insertion_corridor']=corridor
    if not hasattr(server,'rack_pose_cache'):server.rack_pose_cache={}
    server.rack_pose_cache[key]=record
    if server.hardware:
        path=ROOT/'calibration/pickup_transit.json';config=json.loads(path.read_text());config.setdefault('rack_joint_poses',{})[key]=record
        temporary=path.with_suffix('.tmp');temporary.write_text(json.dumps(config,indent=2,allow_nan=False)+'\n');os.replace(temporary,path)

def rack_path(server,start,target,holder,purpose,pickup_settings=None):
    from .rack_insertion import prepare_corridor
    server.last_rack_corridor=None
    key=holder+'/'+purpose;records=getattr(server,'rack_pose_cache',{});persistent=defaults().get('rack_joint_poses',{})
    saved=None
    # Drop and pickup share a target, so either endpoint cache can seed both.
    for candidate in (records.get(key),persistent.get(key),records.get(holder+'/approach'),persistent.get(holder+'/approach')):
        if candidate and cache_compatible(server,candidate) and endpoint_matches(server,np.radians(candidate['joint_deg']).tolist(),target):saved=candidate;break
    cached=saved is not None
    if cached and hasattr(server,'planning_step'):server.planning_step('Reusing cached hover joints; checking current collisions')
    if saved is None and (pickup_settings is not None or purpose=='drop'):
        from .rack_teaching import active_record
        taught=active_record(server.root,holder)
        if taught is not None:
            taught_q=taught['snapshots']['top']['joint_radians']
            if endpoint_matches(server,taught_q,target):saved=dict(joint_deg=np.degrees(taught_q).tolist())
            elif taught.get('planning_mode')=='top_vertical':
                # One nearby endpoint solve above the demonstrated alignment;
                # transfer remains an ordinary checked joint-space trajectory.
                nearby=.5 if np.linalg.norm(taught.get('world_xy_offset_m',[0.,0.]))>1e-9 else .15
                q=server.ik_solver.search(target,taught_q,'tool_axis',valid=lambda candidate:endpoint_matches(server,candidate,target) and np.max(np.abs(np.asarray(candidate)-taught_q))<nearby,stop=lambda:server.stop_requested or server.model_changed,budget=.5,attempts=4,position_tolerance=1e-6,angle_tolerance=1e-5)
                if q is None:raise ValueError('Cannot connect the saved top joints to the vertical approach clearance')
                saved=dict(joint_deg=np.degrees(q).tolist())
    excluded=[];last=None
    if saved:
        q=np.radians(saved['joint_deg']).tolist()
        if endpoint_matches(server,q,target):
            try:
                if pickup_settings is not None:
                    server.last_rack_corridor=prepare_corridor(server,q,pickup_settings,saved.get('insertion_corridor'))
            except (RuntimeError,ValueError) as error:
                if server.stop_requested or server.model_changed:raise
                excluded.append(np.asarray(q));last=error
            else:
                path=joint_line(server,start,q)
                rebuilt=pickup_settings is not None and server.last_rack_corridor is not saved.get('insertion_corridor')
                if not cached or rebuilt:remember(server,key,q,target,server.last_rack_corridor)
                source='cached joint pose; insertion branch rebuilt' if cached and rebuilt else 'cached joint pose (no IK)' if cached else 'new taught hover joints cached'
                return path,source
    # A missing/changed pose gets one bounded endpoint search, never a whole
    # stroke/OMPL retry tree. Once accepted, subsequent uses need no IK.
    stage,_=staging(server,dict(staging_joint_deg=None,clearance_height_m=.28))
    began=time.monotonic()
    for seed in (stage,start,np.asarray(stage)*.9):
        if server.stop_requested or server.model_changed:raise RuntimeError('Stopped during rack transfer')
        budget=1.5-(time.monotonic()-began)
        if budget<=0:break
        def valid(q):return all(np.linalg.norm(np.array(q)-old)>.1 for old in excluded) and endpoint_matches(server,q,target)
        q=server.ik_solver.search(target,seed,'tool_axis',valid=valid,stop=lambda:server.stop_requested or server.model_changed,budget=min(.5,budget),attempts=16,position_tolerance=1e-6,angle_tolerance=1e-5)
        if q is None:continue
        excluded.append(np.asarray(q))
        try:
            corridor=prepare_corridor(server,q,pickup_settings) if pickup_settings is not None else None
            path=joint_line(server,start,q)
        except (RuntimeError,ValueError) as error:last=error;continue
        server.last_rack_corridor=corridor
        remember(server,key,q,target,corridor);return path,'new joint pose cached'
    raise RuntimeError('No quick checked joint transfer to '+holder+'. Save/review its joint pose; no long IK/OMPL fallback was run.'+(' '+str(last) if last else ''))

def transfer_to_stage(server,start,settings):
    stage,_=staging(server,settings);current=server.ik_solver.evaluate(start)[0];radius=np.linalg.norm(current[:2,3])
    def leaves_object(path):
        for q in sampled_positions(path):
            p=server.ik_solver.evaluate(q)[0][:3,3]
            if p[2]<current[2,3]-.001 or np.linalg.norm(p[:2])>radius+.001:return False
        return True
    try:
        direct=joint_line(server,start,stage)
        if leaves_object(direct):return direct,'direct joint retreat toward rack'
    except (RuntimeError,ValueError):
        if server.stop_requested or server.model_changed:raise
    # Only an arbitrary drawing-end departure may need a single nearby IK
    # endpoint. Move up and radially toward the base, rather than a dense
    # fixed-XY lift followed by a separate rotation-only Cartesian solve.
    config=defaults();target=current.copy();distance=min(config.get('retreat_in_m',.05),max(0.,radius-.08))
    if radius>1e-6:target[:2,3]*=(radius-distance)/radius
    target[2,3]+=config.get('retreat_up_m',.06)
    q=server.ik_solver.search(target,start,'tool_axis',valid=lambda candidate:endpoint_matches(server,candidate,target),stop=lambda:server.stop_requested or server.model_changed,budget=.75,attempts=16,position_tolerance=1e-6,angle_tolerance=1e-5)
    if q is None:raise RuntimeError('Nearby up-and-in retreat is not available within the quick search; review the current pose')
    retreat=joint_line(server,start,q)
    if not leaves_object(retreat):raise RuntimeError('Joint retreat would dip below or move outward from the starting tip; no motion retained')
    connection=joint_line(server,q,stage);result=concatenate([retreat,connection]);note_joint_validation(server,result,[retreat,connection])
    return result,'up-and-in retreat, then fixed rack joints'
