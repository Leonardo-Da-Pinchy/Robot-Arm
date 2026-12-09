"""Batch the collision checks of a serial IK loop without changing its result.

A continuation loop (``sample_ik``, the dense reprojection in ``smooth_trace``)
asks for one collision check per accepted IK candidate, which costs one ROS
round trip each. Here a window of steps first runs with the collision check
deferred (every other check, such as the joint-jump limit, still applies),
then all new states are checked in one batch. From the first step that
produced an invalid state, or that failed, the step is rolled back (outputs and
the IK solver's seed cache) and re-run serially with the real check.

Why the result equals the serial loop's: the IK search tries candidates in a
fixed order and returns the first acceptable one. Steps before the first
invalid state only ever accepted states that were valid, which is exactly what
the serial loop would have accepted (and cached). The failing step and every
later step run from the same state the serial loop would have had. The only
difference is wall time inside each search, which can change the outcome only
where a search hits its time budget; that was already timing-dependent.
"""


def run_deferred(count,run,valid,check_many,lists,solver,lookahead=24,on_step=None,failures=(ValueError,)):
    """Equivalent of ``for step in range(count): run(step, valid)``.

    ``run(step, check)`` appends each accepted state to ``lists[-1]`` (with
    matching entries in the other lists) and must use ``check`` wherever the
    serial code calls ``valid``. ``check_many(states)`` returns one bool per
    state. ``failures`` are the exceptions that mean "this step failed" (they
    are re-raised by the serial re-run if it fails too); anything else, such as
    a stop request, propagates immediately.
    """
    states=lists[-1];step=0
    def accept_all(q):return True
    while step<count:
        marks=[];failed=False
        for current in range(step,min(count,step+lookahead)):
            marks.append((current,[len(values) for values in lists],list(solver.cache)))
            try:run(current,accept_all)
            except failures:
                failed=True;break
        first=marks[0][1][-1]
        new=states[first:]
        verdicts=list(check_many(list(new))) if new else []
        if len(verdicts)!=len(new):raise RuntimeError('Batch collision check returned the wrong number of results')
        bad=next((index for index,ok in enumerate(verdicts) if not ok),None)
        if bad is None and not failed:
            for current,_,_ in marks:
                if on_step:on_step(current)
            step=marks[-1][0]+1;continue
        if bad is None:retry=marks[-1]
        else:
            position=first+bad
            retry=[mark for mark in marks if mark[1][-1]<=position][-1]
        for current,_,_ in marks:
            if current>=retry[0]:break
            if on_step:on_step(current)
        for values,length in zip(lists,retry[1]):del values[length:]
        solver.cache=retry[2]
        run(retry[0],valid)
        if on_step:on_step(retry[0])
        step=retry[0]+1
