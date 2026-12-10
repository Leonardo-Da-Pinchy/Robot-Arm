#!/usr/bin/python3
"""Force-envelope IK grid: worker pool == in-process == the former inner loop.

Uses the real arm model and rows along the saved 100 mm tabletop circle.
"""
import json,time,unittest,xml.etree.ElementTree as ET
from types import SimpleNamespace as NS
from unittest.mock import Mock
import numpy as np
from scipy.spatial.transform import Rotation
from pinchy_motion.envelope_grid import RowFailed,build_grid,solve_row
from pinchy_motion.geometry import model_limits
from pinchy_motion.ik import BoundedIK
from pinchy_motion.pickup_transit import ROOT


def former_row(solver,q,target,t,offsets,zero):
    """The loop body build_envelope used before rows were extracted."""
    row=np.empty((len(offsets),6));row[zero]=q
    for indices in (range(zero-1,-1,-1),range(zero+1,len(offsets))):
        seed=q.copy()
        for k in indices:
            shifted=target.copy();shifted[2,3]+=offsets[k]
            for mode in ('full','tool_axis'):  # nominal twist first, free twist as fallback
                found=solver.search(shifted,seed,mode,valid=lambda value:np.max(abs(np.asarray(value)-seed))<.12,stop=lambda:False,budget=.12,attempts=2,position_tolerance=1e-7,angle_tolerance=1e-6)
                if found is not None:break
            if found is None:raise ValueError(f'No continuous IK for pressure corridor at {t:.2f}s / {offsets[k]*1000:.2f}mm; no force plan retained')
            seed=np.asarray(found);row[k]=seed
    return row


class EnvelopeGrid(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text()
        cls.limits=model_limits(ET.fromstring(cls.model))
        solver=BoundedIK(cls.model,cls.limits)
        circle=json.loads((ROOT/'src/pinchy_motion/examples/point_sets/09_tabletop_circle_100mm.json').read_text())
        q=np.array([-0.1427,-0.5676,0.4449,1.0354,-0.8023,0.0046]);nominal=[];poses=[]
        targets=[]
        for p in circle['waypoints'][:13]:
            target=np.eye(4);target[:3,3]=p['xyz'];target[:3,:3]=Rotation.from_euler('xyz',p['rpy_deg'],degrees=True).as_matrix();targets.append(target)
        dense=[]  # rows about 2.5 mm apart, like the envelope's 0.12 s rows
        for a,b in zip(targets,targets[1:]):
            for f in (0.,.5):
                t=a.copy();t[:3,3]=(1-f)*a[:3,3]+f*b[:3,3];dense.append(t)
        for target in dense:
            near=q.copy()
            found=solver.search(target,q,'tool_axis',valid=(lambda v:np.max(abs(np.asarray(v)-near))<.12) if nominal else (lambda v:True),budget=5.,position_tolerance=1e-7,angle_tolerance=1e-6)
            assert found is not None,len(nominal);q=np.asarray(found)
            nominal.append(q);poses.append(solver.evaluate(q)[0])
        cls.nominal=np.array(nominal);cls.poses=poses;cls.times=np.arange(len(nominal))*.12
        cls.offsets=np.unique(np.r_[np.linspace(-.006,0,7),.0005]);cls.zero=int(np.where(cls.offsets==0)[0][0])
        # A realistic, non-empty seed cache, as the live solver has after planning.
        cls.cache=[np.array(q)+d for q in nominal[::3] for d in (0.,.07)]

    def server(self,**changes):
        solver=BoundedIK(self.model,self.limits);solver.cache=[c.copy() for c in self.cache]
        logger=Mock()
        values=dict(ik_solver=solver,stop_requested=False,model_changed=False,model=self.model,limits=self.limits,
            planning_step=Mock(),get_logger=lambda:logger)
        values.update(changes);return NS(**values)

    def test_rows_match_former_loop(self):
        server=self.server();grid=build_grid(server,self.times,self.nominal,self.poses,self.offsets,self.zero,workers=1)
        solver=BoundedIK(self.model,self.limits)
        for i,(t,q,target) in enumerate(zip(self.times,self.nominal,self.poses)):
            solver.cache=[c.copy() for c in self.cache]
            self.assertTrue(np.array_equal(grid[i],former_row(solver,q,target,t,self.offsets,self.zero)),i)

    def test_pool_identical_to_in_process(self):
        serial_server=self.server();began=time.monotonic()
        serial=build_grid(serial_server,self.times,self.nominal,self.poses,self.offsets,self.zero,workers=1);serial_s=time.monotonic()-began
        pooled_server=self.server();began=time.monotonic()
        pooled=build_grid(pooled_server,self.times,self.nominal,self.poses,self.offsets,self.zero,workers=4);pooled_s=time.monotonic()-began
        print(f'\n  {len(self.times)} rows: in-process {serial_s:.2f}s, pool {pooled_s:.2f}s (includes worker start)')
        self.assertTrue(np.isfinite(serial).all())
        self.assertTrue(np.array_equal(serial,pooled))
        pooled_server.get_logger().warn.assert_not_called()  # the pool actually ran
        for server in (serial_server,pooled_server):
            self.assertEqual(len(server.ik_solver.cache),len(self.cache))
            self.assertTrue(all(np.array_equal(a,b) for a,b in zip(server.ik_solver.cache,self.cache)))
        self.assertEqual(pooled_server.planning_step.call_args_list[-1].args[1],len(self.times))

    def test_first_failing_row_in_time_order_is_reported(self):
        poses=[p.copy() for p in self.poses]
        for i in (17,5):poses[i][:3,3]+=[0,0,1.]  # unreachable
        messages=[]
        for workers in (1,4):
            with self.assertRaises(RowFailed) as caught:build_grid(self.server(),self.times,self.nominal,poses,self.offsets,self.zero,workers=workers)
            messages.append(str(caught.exception))
        self.assertEqual(messages[0],messages[1]);self.assertIn(f'at {self.times[5]:.2f}s',messages[0])
        solver=BoundedIK(self.model,self.limits);solver.cache=[c.copy() for c in self.cache]
        with self.assertRaises(ValueError) as former:former_row(solver,self.nominal[5],poses[5],self.times[5],self.offsets,self.zero)
        self.assertEqual(str(former.exception),messages[0])

    def test_stop_is_honoured_and_cache_restored(self):
        for workers in (1,4):
            server=self.server(stop_requested=True)
            with self.assertRaisesRegex(RuntimeError,'stopped'):build_grid(server,self.times,self.nominal,self.poses,self.offsets,self.zero,workers=workers)
            self.assertEqual(len(server.ik_solver.cache),len(self.cache))

    def test_stop_during_pool(self):
        server=self.server();calls=[0]
        def step(*args,**kwargs):
            calls[0]+=1;server.stop_requested=True
        server.planning_step=step
        times=np.tile(self.times,4);nominal=np.tile(self.nominal,(4,1));poses=self.poses*4
        began=time.monotonic()
        with self.assertRaisesRegex(RuntimeError,'stopped'):build_grid(server,times,nominal,poses,self.offsets,self.zero,workers=4)
        self.assertLess(time.monotonic()-began,20)

    def test_without_model_text_falls_back_in_process(self):
        server=self.server(model=None)
        grid=build_grid(server,self.times,self.nominal,self.poses,self.offsets,self.zero,workers=4)
        self.assertTrue(np.array_equal(grid,build_grid(self.server(),self.times,self.nominal,self.poses,self.offsets,self.zero,workers=1)))


if __name__=='__main__':unittest.main(verbosity=2)
