#!/usr/bin/python3
"""The vectorized pressure-corridor check equals the former per-sample loop."""
import json,math,unittest,xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation
from pinchy_motion.force_control import corridor_checks,validate_contacts
from pinchy_motion.geometry import model_limits
from pinchy_motion.ik import BoundedIK

ROOT=Path(__file__).resolve().parents[1]


def reference(server,at,grid,times,offsets,zero,validation_times,summary):
    """The per-sample loop as it was before vectorization (verbatim logic)."""
    checks=[];surface_speeds=[]
    for time_index,t in enumerate(validation_times):
        i=min(len(times)-2,max(0,int(np.searchsorted(times,t,side='right')-1)))
        fraction=float((t-times[i])/(times[i+1]-times[i]))
        nominal_q=at(t);base=(1-fraction)*grid[i,zero]+fraction*grid[i+1,zero]
        nominal_pose=server.ik_solver.evaluate(nominal_q)[0]
        for offset in np.unique(np.r_[offsets,(offsets[:-1]+offsets[1:])/2]):
            k=min(len(offsets)-2,max(0,int(np.searchsorted(offsets,offset,side='right')-1)))
            blend=float((offset-offsets[k])/(offsets[k+1]-offsets[k]))
            lower=(1-blend)*grid[i,k]+blend*grid[i,k+1]
            upper=(1-blend)*grid[i+1,k]+blend*grid[i+1,k+1]
            q=nominal_q+(1-fraction)*lower+fraction*upper-base
            target=nominal_pose.copy();target[2,3]+=offset
            distance,angle=server.ik_solver.errors(q,target,'tool_axis')
            if distance>.00015 or angle>.0015:raise ValueError('Force interpolation exceeds checked Cartesian corridor accuracy')
            if summary and summary['cruise_start_s']-summary['trace_start_s']<=t<=summary['cruise_end_s']-summary['trace_start_s']:
                delta_t=(upper-lower-grid[i+1,zero]+grid[i,zero])/(times[i+1]-times[i])
                delta_offset=((1-fraction)*(grid[i,k+1]-grid[i,k])+fraction*(grid[i+1,k+1]-grid[i+1,k]))/(offsets[k+1]-offsets[k])
                jacobian=server.ik_solver.evaluate(q)[1]
                for normal_rate in (-.0003,0.,.0003):
                    tangent_velocity=(jacobian@(at(t,1)+delta_t+delta_offset*normal_rate))[:2]
                    surface_speeds.append(float(np.linalg.norm(tangent_velocity)))
            checks.append(q.tolist())
    return checks,surface_speeds


class Corridor(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root=ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot()
        solver=BoundedIK(root,model_limits(root));cls.solver=solver
        circle=json.loads((ROOT/'src/pinchy_motion/examples/point_sets/09_tabletop_circle_100mm.json').read_text())
        targets=[]
        for p in circle['waypoints'][:6]:
            t=np.eye(4);t[:3,3]=p['xyz'];t[:3,:3]=Rotation.from_euler('xyz',p['rpy_deg'],degrees=True).as_matrix();targets.append(t)
        # Rows about 2.5 mm apart along the start of the saved circle, like the
        # envelope's 0.12 s rows at drawing speed.
        dense=[]
        for a,b in zip(targets,targets[1:]):
            for f in (0.,.5):
                t=a.copy();t[:3,3]=(1-f)*a[:3,3]+f*b[:3,3];dense.append(t)
        q=np.array([-0.1427,-0.5676,0.4449,1.0354,-0.8023,0.0046]);path=[]
        for target in dense:
            near=q.copy()
            q=np.asarray(solver.search(target,q,'tool_axis',valid=(lambda v:np.max(abs(np.asarray(v)-near))<.12) if path else (lambda v:True),budget=5.,position_tolerance=1e-7,angle_tolerance=1e-6));path.append(q)
        cls.times=np.linspace(0,1.,len(path));path=np.array(path)
        def at(t,derivative=0):
            i=min(len(path)-2,max(0,int(np.searchsorted(cls.times,t,side='right')-1)));dt=cls.times[i+1]-cls.times[i]
            if derivative:return (path[i+1]-path[i])/dt
            f=(t-cls.times[i])/dt;return (1-f)*path[i]+f*path[i+1]
        cls.at=staticmethod(at)
        cls.offsets=np.unique(np.r_[np.linspace(-.003,0,4),.0005]);cls.zero=int(np.where(cls.offsets==0)[0][0])
        grid=np.empty((len(path),len(cls.offsets),6))
        for i,(q,target) in enumerate(zip(path,[solver.evaluate(q)[0] for q in path])):
            grid[i,cls.zero]=q
            for indices in (range(cls.zero-1,-1,-1),range(cls.zero+1,len(cls.offsets))):
                seed=q.copy()
                for k in indices:
                    shifted=target.copy();shifted[2,3]+=cls.offsets[k]
                    # Same continuity limit as build_envelope.
                    found=None
                    for attempts in (2,16):
                        found=solver.search(shifted,seed,'tool_axis',valid=lambda v,s=seed:np.max(abs(np.asarray(v)-s))<.12,budget=2.,attempts=attempts,position_tolerance=1e-7,angle_tolerance=1e-6)
                        if found is not None:break
                    assert found is not None,(i,k)
                    seed=np.asarray(found);grid[i,k]=seed
        assert np.isfinite(grid).all();cls.grid=grid
        cls.server=SimpleNamespace(ik_solver=solver,stop_requested=False,model_changed=False)

    def compare(self,validation_times,summary,grid=None):
        grid=self.grid if grid is None else grid
        args=(self.server,self.at,grid,self.times,self.offsets,self.zero,validation_times,summary)
        try:old=reference(*args)
        except ValueError as error:old=error
        try:new=corridor_checks(*args)
        except ValueError as error:new=error
        if isinstance(old,Exception):
            self.assertIsInstance(new,ValueError);self.assertEqual(str(old),str(new));return None
        self.assertNotIsInstance(new,Exception,new)
        self.assertEqual(old[0],new[0])  # identical states, bit for bit, in the same order
        self.assertEqual(len(old[1]),len(new[1]))
        np.testing.assert_allclose(sorted(old[1]),sorted(new[1]),rtol=0,atol=1e-12)
        return new

    def test_identical_states_and_speeds(self):
        times=np.unique(np.r_[np.arange(0,1.,.02),1.])
        summary=dict(trace_start_s=0.,cruise_start_s=.1,cruise_end_s=.9)
        result=self.compare(times,summary)
        self.assertIsNotNone(result);self.assertEqual(len(result[0]),len(times)*(2*len(self.offsets)-1))
        self.assertTrue(result[1])

    def test_no_summary_means_no_speeds(self):
        result=self.compare(np.unique(np.r_[np.arange(0,1.,.02),1.]),None)
        self.assertEqual(result[1],[])

    def test_same_rejection_when_corridor_is_inaccurate(self):
        grid=self.grid.copy();grid[2,0,1]+=.05  # one bad correction state
        self.compare(np.unique(np.r_[np.arange(0,1.,.02),1.]),None,grid)

    def test_stop_is_honoured(self):
        server=SimpleNamespace(ik_solver=self.solver,stop_requested=True,model_changed=False)
        with self.assertRaisesRegex(RuntimeError,'Stopped'):
            corridor_checks(server,self.at,self.grid,self.times,self.offsets,self.zero,np.array([0.,.5]),None)


class ContactBatch(unittest.TestCase):
    """validate_contacts: duplicates checked once, batch and per-state paths agree."""
    def server(self,batch):
        seen=[];progress=[]
        def check_state_batch(states,check):
            seen.extend(map(tuple,states));return [SimpleNamespace(valid=True,contacts=[],constraint_result=[]) for _ in states]
        server=SimpleNamespace(stop_requested=False,model_changed=False,BATCH_STATES=3,check_bounds=lambda q:None,
            planning_step=lambda *a:progress.append(a),check_state_batch=check_state_batch,batch_validity_ready=lambda:batch,
            check_validity_response=lambda r:None)
        return server,seen,progress

    def test_duplicates_are_checked_once_in_first_order(self):
        server,seen,progress=self.server(True)
        states=[[0.]*6,[1.]*6,[0.]*6,[2.]*6,[1.]*6,[3.]*6,[4.]*6]
        validate_contacts(server,states,0.)
        self.assertEqual(seen,[(0.,)*6,(1.,)*6,(2.,)*6,(3.,)*6,(4.,)*6])
        self.assertEqual(progress[-1][1:],(5,5,'states'))

    def test_bounds_failure_is_raised(self):
        server,seen,_=self.server(True)
        def bounds(q):
            if q[0]>1.5:raise ValueError('Command/IK state exceeds calibrated bounds')
        server.check_bounds=bounds
        with self.assertRaisesRegex(ValueError,'bounds'):validate_contacts(server,[[0.]*6,[2.]*6],0.)

    def test_invalid_state_rejects(self):
        server,seen,_=self.server(True)
        def check_state_batch(states,check):
            return [SimpleNamespace(valid=q[0]!=1.,contacts=[],constraint_result=[]) for q in states]
        server.check_state_batch=check_state_batch
        def response(result):
            if not result.valid:raise RuntimeError('Collision/invalid state: joint or scene constraints')
        server.check_validity_response=response
        with self.assertRaisesRegex(RuntimeError,'Collision'):validate_contacts(server,[[0.]*6,[1.]*6,[2.]*6],0.)


if __name__=='__main__':unittest.main(verbosity=2)
