"""Preflight the whole rack corridor; reuse its joint branch for axial moves.

No motor I/O. Stored geometry never substitutes for current collision checks.
"""
import copy
import numpy as np
from .pickup import poses
from .paths import CartesianCurve,sample_ik,timed_trace
from .geometry import sampled_positions,segment_coefficients,evaluate


def stopped(server):return server.stop_requested or server.model_changed


def check_corridor(server,record,top,bottom):
    distances=np.asarray(record['distances'],float);positions=np.asarray(record['positions'],float)
    length=float(np.linalg.norm(bottom[:3,3]-top[:3,3]))
    if distances.ndim!=1 or len(distances)<2 or positions.shape!=(len(distances),6) or not np.isfinite(positions).all() or not np.isfinite(distances).all() or abs(distances[0])>1e-9 or abs(distances[-1]-length)>1e-8 or np.any(np.diff(distances)<=0):raise ValueError('Rack corridor cache geometry changed')
    for distance,q in zip(distances,positions):
        server.valid(q.tolist());actual=server.ik_solver.evaluate(q)[0];target=top[:3,3]+(bottom[:3,3]-top[:3,3])*distance/length
        if np.linalg.norm(actual[:3,3]-target)>.000002 or np.linalg.norm(actual[:3,2]-bottom[:3,2])>.00002:raise ValueError('Rack corridor cache no longer matches the live tool/holder')
    server.validate_states(positions.tolist(),lambda:stopped(server))
    return record


def prepare_corridor(server,top_q,settings,saved=None):
    top,bottom=poses(server.root,settings)
    progress=getattr(server,'planning_step',None)
    if progress:progress('Checking full rack insertion before approach')
    if saved:
        try:
            check_corridor(server,saved,top,bottom)
            if np.max(np.abs(np.asarray(saved['positions'][0])-top_q))<1e-7:
                axial_path(server,top_q,bottom,settings,saved,settings['speed_m_s'],fixed_branch=True)
                return saved
        except (ValueError,KeyError,TypeError):pass
    def valid(q):
        try:server.valid(q);return True
        except (ValueError,RuntimeError):return False
    from .rack_teaching import active_record,review,sample_pose
    taught=active_record(server.root,settings['holder'])
    curve=CartesianCurve([top,bottom])
    if taught is None or taught.get('planning_mode')=='top_vertical':
        distances,positions=sample_ik(curve,'tool_axis',top_q,server.ik_solver,valid,lambda:stopped(server),step=.001,progress=(lambda done,total:progress('Checking full rack insertion',done,total,'IK samples')) if progress else None)
    else:
        report=review(server.root,taught);original=sample_pose(server.root,taught['snapshots']['top']);shift=float((top[:3,3]-original[:3,3])@top[:3,2])
        grid=[0.,report['middle_depth_m'],report['length_m']];guide=np.asarray([taught['snapshots'][k]['joint_radians'] for k in ('top','middle','bottom')]);distances=np.linspace(0,curve.length,max(2,int(np.ceil(curve.length/.001))+1));positions=[list(top_q)]
        for i,distance in enumerate(distances[1:],1):
            seed=np.array([np.interp(distance+shift,grid,guide[:,j]) for j in range(6)])
            def continuous(q):return max(abs(np.asarray(q)-positions[-1]))<=.15 and valid(q)
            q=server.ik_solver.search(curve.evaluate(distance,'tool_axis'),seed,'tool_axis',valid=continuous,stop=lambda:stopped(server),budget=.35,attempts=3,position_tolerance=1e-6,angle_tolerance=1e-5)
            if q is None or not continuous(q):raise ValueError('Taught joint snapshots cannot form a continuous checked insertion; no partial path retained')
            positions.append(q)
            if progress:progress('Checking taught insertion',i,len(distances)-1,'IK samples')
        positions=np.asarray(positions)
    record=dict(distances=distances.tolist(),positions=positions.tolist())
    check_corridor(server,record,top,bottom)
    # Validate the actual retimed spline, not just IK knots, before accepting
    # the approach. This also covers the reverse/extraction geometry.
    axial_path(server,top_q,bottom,settings,record,settings['speed_m_s'])
    return record


def axial_path(server,start,target,settings,record,speed,fixed_branch=False):
    from .pickup_transit import note_joint_validation
    if stopped(server):raise RuntimeError('Stopped during rack insertion planning')
    context=getattr(server,'joint_validation_context',None)
    scoped=bool(context and context['request_id']==server.request_id and context['model']==server.model)
    key=(tuple(start),target.tobytes(),speed,settings['holder'],settings['insertion_m'],fixed_branch)
    if scoped:
        saved=context.setdefault('rack_axial_paths',{}).get(key)
        if saved is not None and server.validation_digest(saved,context['scene']) in context['checked']:return copy.deepcopy(saved)
    top,bottom=poses(server.root,settings);axis=(bottom[:3,3]-top[:3,3]);axis/=np.linalg.norm(axis);now=server.ik_solver.evaluate(start)[0]
    def depth(p):
        delta=p[:3,3]-top[:3,3];d=float(delta@axis)
        if d<-.0002 or d>settings['insertion_m']+.0002 or np.linalg.norm(delta-d*axis)>.0002 or np.linalg.norm(p[:3,2]-top[:3,2])>.002:raise ValueError('Rack motion left the preflighted insertion line')
        return float(np.clip(d,0,settings['insertion_m']))
    a,b=depth(now),depth(target)
    if abs(a-b)<1e-5:
        from .job_planning import stationary
        return stationary(start,.1)
    curve=CartesianCurve([now,target]);n=max(2,int(np.ceil(abs(b-a)/.001))+1);distances=np.linspace(0,curve.length,n);positions=[list(start)]
    grid=np.asarray(record['distances']);qs=np.asarray(record['positions'])
    for distance in distances[1:]:
        if stopped(server):raise RuntimeError('Stopped during rack insertion planning')
        d=a+(b-a)*distance/curve.length;seed=np.array([np.interp(d,grid,qs[:,i]) for i in range(6)])
        desired=curve.evaluate(distance,'tool_axis')
        def valid(q):
            if max(abs(np.asarray(q)-positions[-1]))>.15:return False
            try:server.valid(q);return True
            except (ValueError,RuntimeError):return False
        q=seed.tolist()
        distance_error,axis_error=server.ik_solver.errors(q,desired,'tool_axis')
        if fixed_branch:
            if distance_error>.0002 or axis_error>.002:raise RuntimeError('Saved fixed extraction branch no longer matches the insertion line')
        elif max(distance_error,axis_error)>1e-6:
            q=server.ik_solver.search(desired,seed,'tool_axis',valid=valid,stop=lambda:stopped(server),budget=.3,attempts=2,position_tolerance=1e-6,angle_tolerance=1e-5)
        if q is None or not valid(q):raise RuntimeError('Preflighted rack branch cannot connect to the measured start')
        positions.append(q)
    result,_=timed_trace(curve,distances,np.asarray(positions),server.ik_solver,server.limits,'tool_axis',speed,.003,[False],.1,.1,False,False,stop=lambda:stopped(server),time_step=.25)
    states=list(sampled_positions(result))
    for q in states:depth(server.ik_solver.evaluate(q)[0])
    # Validate actual JTC polynomial speed at the original 20 ms cadence,
    # independently of the smaller controller message's knot spacing.
    for first,last in zip(result.joint_trajectory.points,result.joint_trajectory.points[1:]):
        dt,c=segment_coefficients(first,last);times=np.linspace(0,dt,max(2,int(np.ceil(dt/.02))+1));qs=evaluate(c,times);qd=evaluate(c,times,1)
        _,jac,_=server.ik_solver.evaluate_many(qs)
        if np.linalg.norm(np.einsum('nij,nj->ni',jac,qd),axis=1).max()>speed*1.05+1e-8:raise ValueError('Rack interpolation exceeds its insertion speed')
    server.validate_states(states,lambda:stopped(server));note_joint_validation(server,result)
    if scoped:context['rack_axial_paths'][key]=copy.deepcopy(result)
    return result
