#!/usr/bin/python3
"""Batched (deferred) collision checks give exactly the serial IK loop's result."""
import random,unittest,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from pinchy_motion.deferred_validation import run_deferred
from pinchy_motion.geometry import model_limits
from pinchy_motion.ik import BoundedIK
from pinchy_motion.paths import CartesianCurve,sample_ik,TraceIncomplete

ROOT=Path(__file__).resolve().parents[1]


class FakeSolver:
    def __init__(self):self.cache=[]


class HelperTests(unittest.TestCase):
    """The helper alone, against a serial reference with random failures."""
    def scenario(self,seed,lookahead):
        rng=random.Random(seed);count=rng.randint(1,60)
        # Step s yields candidates in a fixed order; serial accepts the first valid one.
        candidates=[[rng.random() for _ in range(rng.randint(1,3))] for _ in range(count)]
        invalid={c for row in candidates for c in row if rng.random()<.15}
        def make():
            solver=FakeSolver();states=[];steps=[]
            def run(step,check):
                for c in candidates[step]:
                    if check(c):
                        states.append(c);steps.append(step);solver.cache=[c]+solver.cache[:3];return
                raise ValueError(f'step {step} has no valid candidate')
            return solver,states,steps,run
        solver,states,steps,run=make();serial_error=None
        try:
            for step in range(count):run(step,lambda c:c not in invalid)
        except ValueError as error:serial_error=str(error)
        serial=(list(states),list(steps),list(solver.cache),serial_error)
        solver,states,steps,run=make();calls=[];error=None
        def check_many(batch):calls.append(len(batch));return [c not in invalid for c in batch]
        try:run_deferred(count,run,lambda c:c not in invalid,check_many,[steps,states],solver,lookahead=lookahead)
        except ValueError as e:error=str(e)
        return serial,(states,steps,solver.cache,error),calls

    def test_matches_serial_for_random_scenarios(self):
        for seed in range(400):
            for lookahead in (1,3,24):
                serial,deferred,_=self.scenario(seed,lookahead)
                self.assertEqual(serial,deferred,(seed,lookahead))

    def test_stop_propagates_immediately(self):
        def run(step,check):raise RuntimeError('Cartesian path stopped')
        with self.assertRaisesRegex(RuntimeError,'stopped'):
            run_deferred(5,run,lambda q:True,lambda b:[True]*len(b),[[]],FakeSolver())

    def test_batches_replace_single_checks(self):
        serial,deferred,calls=self.scenario(3,24)
        self.assertEqual(serial,deferred);self.assertLess(len(calls),10)


class SampleIkEquivalence(unittest.TestCase):
    """Real solver and URDF: deferred sample_ik returns the identical trace."""
    @classmethod
    def setUpClass(cls):
        root=ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot()
        cls.root=root;cls.limits=model_limits(root)

    def trace(self,blocked,check_many):
        solver=BoundedIK(self.root,self.limits)
        start=np.array([-0.1427,-0.5676,0.4449,1.0354,-0.8023,0.0046])
        first=solver.evaluate(start)[0];transforms=[first]
        for angle in np.linspace(0,np.pi/2,7)[1:]:
            t=first.copy();t[:3,3]+=[.03*(np.cos(angle)-1),.03*np.sin(angle),0.];transforms.append(t)
        curve=CartesianCurve(transforms,'spline')
        checked=[]
        def valid(q):checked.append(tuple(q));return not blocked(q)
        try:
            d,p=sample_ik(curve,'tool_axis',start,solver,valid,lambda:False,check_many=check_many)
            return ('ok',d.tolist(),p.tolist())
        except TraceIncomplete as error:return ('incomplete',str(error),error.distance)

    def test_identical_without_collisions(self):
        free=lambda q:False
        serial=self.trace(free,None)
        deferred=self.trace(free,lambda batch:[True]*len(batch))
        self.assertEqual(serial[0],'ok');self.assertEqual(serial,deferred)

    def test_identical_failure_with_a_blocked_region(self):
        # A wrist_flex band the trace cannot get past: same failure and message.
        def blocked(q):return 1.10<q[3]<1.12
        serial=self.trace(blocked,None);self.assertEqual(serial[0],'incomplete')
        deferred=self.trace(blocked,lambda batch:[not blocked(q) for q in batch])
        self.assertEqual(serial,deferred)

    def test_identical_when_candidates_are_rejected_but_trace_completes(self):
        # Reject about a third of exact states (by their bits): the search must
        # move on to other candidates, as after a real collision.
        rejected=[0]
        def blocked(q):
            hit=int(abs(q[0])*1e12)%3==0;rejected[0]+=hit;return hit
        serial=self.trace(blocked,None)
        self.assertEqual(serial[0],'ok');self.assertGreater(rejected[0],5)
        deferred=self.trace(blocked,lambda batch:[not blocked(q) for q in batch])
        self.assertEqual(serial,deferred)


class SmoothTraceEquivalence(unittest.TestCase):
    """Dense reprojection in smooth_trace: deferred checks, identical result."""
    def run_smooth(self,blocked,deferred):
        from pinchy_motion.stroke_search import smooth_trace
        case=SampleIkEquivalence();SampleIkEquivalence.setUpClass()
        solver=BoundedIK(case.root,case.limits)
        start=np.array([-0.1427,-0.5676,0.4449,1.0354,-0.8023,0.0046])
        first=solver.evaluate(start)[0];transforms=[first]
        for angle in np.linspace(0,np.pi/2,7)[1:]:
            t=first.copy();t[:3,3]+=[.03*(np.cos(angle)-1),.03*np.sin(angle),0.];transforms.append(t)
        curve=CartesianCurve(transforms,'spline')
        d,q=sample_ik(curve,'tool_axis',start,solver,lambda q:True,lambda:False)
        check=(lambda batch:[not blocked(x) for x in batch]) if deferred else None
        try:
            distances,positions,_=smooth_trace(curve,'tool_axis',d,q,solver,lambda x:not blocked(x),lambda:False,check_many=check)
            return ('ok',distances.tolist(),positions.tolist())
        except ValueError as error:return ('rejected',str(error))

    def test_identical_without_collisions(self):
        serial=self.run_smooth(lambda q:False,False);self.assertEqual(serial[0],'ok')
        self.assertEqual(serial,self.run_smooth(lambda q:False,True))

    def test_identical_rejection(self):
        blocked=lambda q:int(abs(q[0])*1e12)%7==0
        self.assertEqual(self.run_smooth(blocked,False),self.run_smooth(blocked,True))


if __name__=='__main__':unittest.main(verbosity=2)
