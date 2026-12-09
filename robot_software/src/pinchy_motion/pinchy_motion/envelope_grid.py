"""Force-envelope IK grid, one independent time row at a time.

Each row walks from the nominal joint state outward through the normal
offsets with the same continuous IK search ``build_envelope`` always used.
Every row starts from the same snapshot of the solver's seed cache, so a row's
joints do not depend on which rows ran before it or in which process: the
worker-pool grid and the in-process grid are identical, and a replan of the
same stroke reproduces it. The grid is still checked afterwards (geometry,
surface speed and every contact state), exactly as before.

Worker processes avoid contention with the motion server's ROS executor
threads for the interpreter lock, which made in-process searches several
times slower than the same search alone, and run rows in parallel.
"""
import multiprocessing
import os
import signal
import time
from concurrent.futures import FIRST_COMPLETED, ProcessPoolExecutor, wait

import numpy as np

PHASE = 'Building continuous pressure correction branch'
MIN_POOL_ROWS = 16
WORKERS = 4


class RowFailed(ValueError):
    pass


def solve_row(solver, cache, q, target, t, offsets, zero, stop=lambda: False, normal=(0., 0., 1.)):
    """Offsets move the tip along the outward surface normal (world +Z for the table)."""
    normal = np.asarray(normal, dtype=float)
    solver.cache = [np.array(c) for c in cache]
    row = np.empty((len(offsets), 6)); row[zero] = q
    for indices in (range(zero - 1, -1, -1), range(zero + 1, len(offsets))):
        seed = np.array(q, dtype=float)
        for k in indices:
            shifted = np.array(target, dtype=float); shifted[:3, 3] += offsets[k] * normal
            # Keep the nominal row's full orientation (twist about the pen too) so the solution
            # varies smoothly from row to row; a free twist let neighbouring rows choose
            # different twists, and blending between them wobbled the tip speed at deep levels.
            # Free twist remains the fallback where the fixed orientation has no solution.
            found = None
            for mode in ('full', 'tool_axis'):
                found = solver.search(shifted, seed, mode, valid=lambda value: np.max(abs(np.asarray(value) - seed)) < .12,
                    stop=stop, budget=.12, attempts=2, position_tolerance=1e-7, angle_tolerance=1e-6)
                if found is not None:
                    break
            if found is None:
                raise RowFailed(f'No continuous IK for pressure corridor at {t:.2f}s / {offsets[k]*1000:.2f}mm; no force plan retained')
            seed = np.asarray(found); row[k] = seed
    return row


_worker = None


def _start_worker(model, limits, cache, offsets, zero, normal=(0., 0., 1.)):
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # the parent owns Stop/shutdown
    global _worker
    from .ik import BoundedIK
    _worker = (BoundedIK(model, limits), cache, offsets, zero, np.asarray(normal, dtype=float))


def _worker_row(index, q, target, t):
    solver, cache, offsets, zero, normal = _worker
    try:
        return index, solve_row(solver, cache, q, target, t, offsets, zero, normal=normal), None
    except RowFailed as error:
        return index, None, str(error)


def build_grid(server, times, nominal, poses, offsets, zero, workers=None, normal=(0., 0., 1.)):
    """Return the (rows, offsets, 6) grid or raise the first row's failure in time order."""
    solver = server.ik_solver
    cache = [np.array(c) for c in solver.cache]
    stopped = lambda: server.stop_requested or server.model_changed
    workers = WORKERS if workers is None else workers
    try:
        if workers > 1 and len(times) >= MIN_POOL_ROWS and isinstance(getattr(server, 'model', None), str):
            try:
                return _pooled(server, times, nominal, poses, offsets, zero, cache, stopped, min(workers, os.cpu_count() or 1), normal)
            except _PoolUnavailable as error:
                server.get_logger().warn(f'Pressure corridor worker pool unavailable ({error}); solving rows in-process')
        grid = np.empty((len(times), len(offsets), 6))
        for i, (t, q, target) in enumerate(zip(times, nominal, poses)):
            if stopped(): raise RuntimeError('Force corridor planning stopped')
            grid[i] = solve_row(solver, cache, q, target, t, offsets, zero, stopped, normal)
            if i % 10 == 0: server.planning_step(PHASE, i, len(times), 'time rows')
        return grid
    finally:
        solver.cache = cache  # same seed cache afterwards whichever path ran


class _PoolUnavailable(RuntimeError):
    pass


def _pooled(server, times, nominal, poses, offsets, zero, cache, stopped, workers, normal=(0., 0., 1.)):
    grid = np.empty((len(times), len(offsets), 6)); failures = {}; done = 0
    try:
        pool = ProcessPoolExecutor(workers, mp_context=multiprocessing.get_context('spawn'), initializer=_start_worker,
            initargs=(server.model, server.limits, cache, np.asarray(offsets, dtype=float), int(zero), tuple(float(c) for c in normal)))
    except Exception as error:
        raise _PoolUnavailable(str(error)) from error
    try:
        try:
            pending = {pool.submit(_worker_row, i, np.asarray(q, dtype=float), np.asarray(target, dtype=float), float(t))
                for i, (t, q, target) in enumerate(zip(times, nominal, poses))}
        except Exception as error:
            raise _PoolUnavailable(str(error)) from error
        last_progress = 0.
        while pending:
            if stopped(): raise RuntimeError('Force corridor planning stopped')
            finished, pending = wait(pending, timeout=.05, return_when=FIRST_COMPLETED)
            for future in finished:
                try: index, row, failure = future.result()
                except Exception as error:  # a worker died or could not start
                    raise _PoolUnavailable(str(error)) from error
                if failure is not None: failures[index] = failure
                else: grid[index] = row
                done += 1
            if time.monotonic() - last_progress > .5:
                server.planning_step(PHASE, done, len(times), 'time rows'); last_progress = time.monotonic()
        server.planning_step(PHASE, done, len(times), 'time rows')
        if failures: raise RowFailed(failures[min(failures)])
        return grid
    finally:
        pool.shutdown(wait=False, cancel_futures=True)
