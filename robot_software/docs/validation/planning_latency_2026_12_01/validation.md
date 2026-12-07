# Complete-job planning latency — December 1, 2026

## Observed owner run and isolated comparison

The owner's log records front-cylinder job request at 1796182079.851264 and plan
completion at 1796182161.447901: **81.596637 seconds**. Connected configuration
selection took about 21.15 s, timing/TCP validation 21.40 s, stroke/approach
collision work about 10.36 s, and final job work about 28.69 s. These phases include
Python, ROS transport and scheduling; they are not pure IK timings.

A read-only benchmark launched its own calibrated mock, with the same job JSON,
reviewed limits, nominal model and example-floor scene, on a private ROS domain.
The final matched comparison includes the normal RViz view with Mesa rendering.
It created no execution client and never opened the physical servo port. The
owner's running hardware stack was not restarted or commanded.

| Unprofiled run | Full request-to-response | Planned motion duration | Timed points |
| --- | ---: | ---: | ---: |
| Original numerical source, RViz enabled | 65.979175 s | 19.510476 s | 886 |
| Final revised source, RViz enabled | 40.068351 s | 19.512916 s | 886 |

This is **1.65× faster / 39.27% less waiting** in this comparison, not an assertion
of fixed latency for every start pose/job. Joint trajectories need not be byte
identical: finite numerical searches and time budgets can select different
solutions, and exact timestamp arithmetic differs at floating-point roundoff.
All original requested geometry, normals, speed band and validation thresholds
remain enforced. Inputs/model/outputs and baseline source are archived here.
Initial headless runs measured 77.14 s before / 37.91 s after an intermediate
revision. The final revision additionally retains the legacy floating-boundary
oversampling. Later headless runs under changed desktop/background conditions
measured 141.46 s before / 102.66 s after. These demonstrate substantial runtime
variability, not a universally fixed 38–40 second latency. No host clock/power
settings were changed; the cause of the variability was not conclusively isolated.
All reports are retained (initial/headless subdirectories). The final RViz pair
was run sequentially without other tests running concurrently.

The benchmark also exposed a pre-existing mock-launch scope leak: the control
include's `rviz:=false` overwrote the application's requested `rviz:=true`.
Both mock entry points now scope that include. The final GUI runs verified a
real RViz process; an earlier attempted GUI run without one is not used above.
The live owner run had a different held posture and a bidirectional fallback;
the private mock comparison used a zero start and local continuation. An initial
diagnostic profiler run had substantial overhead and is not used for this ratio.

## Implemented changes

- Reuse residual/Jacobian calculations only for byte-identical joint angles
  within one numerical IK search. No solution/validity verdict is cached here.
- Batch FK/Jacobian arithmetic for the same original TCP validation samples,
  including the same central-difference acceleration checks, in bounded batches.
- Cache polynomial extrema only for identical coefficient bytes, duration and
  derivative. Cache is bounded (16,384 entries) and returned arrays read-only.
  Every caller still checks its current limits/scalings; no collision result is
  cached and no collision sample is removed.
- Subtract integer ROS timestamps before conversion to seconds. Moving an
  unchanged segment later in a job therefore preserves its polynomial math.

Validation density, tolerances, speed bands, continuity/joint bounds, operation
locking, controller/hardware ownership and all existing planning budgets remain
unchanged. No analytic IK or GPU dependency was added.

## Verification

- **5 math-equivalence tests passed**: scalar/batched FK and Jacobians at bounds
  and random poses; unchanged timing sample sequence/central differences;
  cancellation; independent polynomial roots; exact time translation; retained
  legacy temporal oversampling.
- **10 IK, 21 path, 8 speed-range and 5 geometry tests passed**.
- **2 whole-stroke regressions passed**. An older test required a particular
  greedy failure from an earlier tool/range model; that assertion also failed
  on the original source before these changes. It now checks the complete
  validated current-model path with exactly preserved held start, without
  requiring an unnecessary retry. The separate failed-greedy/alternative-start
  regression and existing path optimizer/rejection tests remain active.
- **4 complete ROS job tests passed**, including preview with no motion,
  simulated execution, per-step progress, single-use token/replay rejection,
  later-step failure, scene change, Stop/cancel and both application layers.
- A 100-query nearby-pose microbenchmark (one seed; no collision RPCs) solved
  99/100: median **6.744633 ms**, p95 **7.256883 ms**. This is not a reachability
  proof or full job rate; the one unsuccessful finite attempt remains explicit.
- The original saved trajectory still passes revised validation: cold
  mathematical-extrema check 3.119024 s, exact-repeat check 0.163449 s. Every
  bound/rate check still runs; only its mathematical extrema are reused.
- `git diff --check` passed. Python packages use installed source symlinks.

To repeat on the current source from a prepared ROS shell:

```bash
python3 tools/benchmark_job_planning.py --rviz --out /tmp/pinchy-job-benchmark
```

No physical motion/torque command was issued. The owner's currently running
planner still has its previously imported code; use normal controlled startup
to load this revision. Physical surface contact/drawing coverage remains
unqualified. Initial polynomial checks and per-state collision-service round
trips still cost time; larger/difficult jobs need further measured optimization
and the documented job segmentation design, not relaxed checks.
