# Planning performance

Measured on the Jetson Orin Nano (mock stack, `tools/test_tabletop_force_system.py`
and a plan-only probe of the same saved 100 mm tabletop circle,
`examples/point_sets/09_tabletop_circle_100mm.json`), December 8, 2026.

| Plan | Before | After |
| --- | --- | --- |
| Circle with automatic pressure (`regulate`) | 496 s planning (578 s test wall time) | 56–80 s planning (131–148 s test wall time), 4 runs |
| Circle, pen-up approach, no pressure | about 75 s (estimated from the force run's stroke phases) | 54–57 s warm; 85 s on the first plan after startup |

The pressure-plan phases that changed:

| Phase | Before | After |
| --- | --- | --- |
| Building continuous pressure correction branch (IK grid) | 79 s | about 5 s |
| Checking pressure correction geometry and surface speed | 157 s | about 1.1 s |
| Checking bounded nib/table contact corridor (24,814 states) | 128 s | about 4.5 s |
| Stroke collision samples | 8–10 s | about 2.8 s |

Every plan now logs `PLAN_EVENT {"event": "planning_timing", ...}` with wall
time per planning phase and the batch collision totals, so later runs can be
compared from the motion server log.

## What changed, and why results are unchanged

No check was removed, thinned or relaxed. Each change either computes the same
result faster, or (for the IK grid) is verified exactly as before.

1. **Batch collision checks.** `pinchy_moveit_capabilities` adds the move_group
   capability `BatchStateValidity`, serving `/pinchy_motion/check_states`
   (`pinchy_motion_interfaces/srv/CheckStates`). Under one read lock on the
   same live planning scene, it applies the request's robot state, including
   attached-object diffs, then checks each joint vector with the same
   `CollisionRequest` as `/check_state_validity` (group, contacts and contact
   limit). The motion server sends up to 256 states per request. If the
   capability is unavailable, it warns once and falls back to one
   `/check_state_validity` call per state. Joint bounds are still checked first
   in Python, and the first failure in trajectory order is still the one
   reported.
2. **Deferred checks in continuous IK** (`deferred_validation.py`, used by
   `sample_ik` and `smooth_trace`). IK steps run ahead, accepting each
   candidate, and the new states are then checked in one batch. At the first
   invalid state, the outputs and the solver seed cache roll back to that step,
   which re-runs with per-state checks. The accepted path, failure and
   rejection messages are identical to the serial search.
3. **Contact corridor states** are de-duplicated (first-occurrence order) and
   batch checked with the unchanged per-state contact proof
   (`check_contact`).
4. **Corridor geometry and surface-speed check** (`corridor_checks`) evaluates
   the same interpolated states with `evaluate_many`, instead of one FK per
   sample. It produces bit-identical states and speeds and the same rejection
   messages.
5. **Pressure-correction IK grid** (`envelope_grid.py`). Each time row is
   independent, so rows are solved in up to 4 worker processes. These avoid
   the server's interpreter-lock contention (below). Every row starts from one
   snapshot of the solver seed cache, so the pooled grid is identical to the
   in-process fallback, and a replan of the same stroke reproduces it. The
   solver cache is restored afterwards. One small behaviour change: the grid
   no longer leaves its solutions in the live solver's seed cache.
   With fewer than 16 rows, without model text, or if workers cannot start, it
   solves rows in-process.

## Controller rejection of force plans (fixed)

The intermittent "Controller rejected job operation" came from `arm_controller`:
`Velocity of last trajectory point of joint shoulder_pan is not zero`. The
final combined check, `prepare_trajectory(..., rescale=False)`, accepted a
required time scale up to `1 + 1e-6` but still applied it to every point time.
A stroke timed exactly at its joint limits can need a factor like
1.0000000107. That moved the approach/stroke junction by 87 ns while
`trace_start_s` kept the unscaled time, so `split_approach` cut the pen-up
approach one point early, while it was still moving. It was intermittent
because it depends on the randomized pen-up approach and rounding at the limit
(reproduced in 1 of 4 plans).

- A validation-only pass (`rescale=False`) now leaves times and derivatives
  exactly as timed. A factor within `1e-6` is rounding inside the 5 % timing
  margin; larger factors still reject the plan.
- `split_approach` now refuses, at planning time, any approach that does not
  end exactly at rest on the stroke's first point. This case can no longer
  reach the controller as a moving goal.

## Verification

New tests:

- `tools/test_batch_state_validity_system.py`: compares the batch service with
  `/check_state_validity` state by state, on verdicts and every contact. It
  covers 1,500 random states, 255 states pressed up to 10 mm into a table at
  the calibrated height, the same states with the pen payload removed, and the
  current state; it also checks that bad requests are rejected. Result:
  1,756 states, 575 invalid, 2,149 contacts, 0 mismatches. Per state, batch
  was about 0.1–0.3 ms against 1–17 ms.
- `tools/test_deferred_validation.py`: compares the helper with a serial
  reference on 1,200 random scenarios. It also checks `sample_ik` and
  `smooth_trace` against the serial search on the real arm model with free,
  partly rejected and blocked paths.
- `tools/test_force_corridor_vectorized.py`: the vectorized corridor check
  against the former per-sample loop, plus contact-batch behaviour.
- `tools/test_envelope_grid.py`: pooled grid against the in-process grid
  against the former inner loop, first-failing-row reporting, Stop handling
  and cache restoration.
- `tools/test_approach_split.py`: the junction regression above. It fails on
  the previous `geometry.py`.

Comparing preview events from before and after, the stroke is identical: same
start selection, same contact timing, and a contact span of 18.227 s in both.
Only the pen-up approach differs, because it comes from OMPL's randomized
planner.

System tests that pass with these changes: `tabletop_force` (3 of 3 runs,
including execution), `bounded_speed`, `pen_tilt`, `jobs`, `ordered_job`,
`force_controller`, `tcp_telemetry`, `cartesian` (Mock suite), `grabber`,
`empty_pickup`, `pickup_teach` and `batch_state_validity`.

Failing identically on the unchanged commit (`38855e1`), so these are not caused
by this work:

- `wrist_system` and the `HardwareCartesian` suite: the emulated-hardware stack
  does not report ready within the fixture's 50 s.
- `cartesian` `test_07`: the pose panel's default speed is 60, not 30.
- The rack and pickup suites (`payload_rack`, `pen_handling`,
  `pickup_staging`, `rack_insertion`, `taught_rack`, `vertical_rack`), and
  unit test `test_tool_payload`. Saved rack teaching or the payload reference
  no longer matches the current model/calibration ("Rack teaching is stale",
  "Change outside pen payload relocation", "Acknowledge the teaching
  warnings", "Review this expectation if the model/fixture changes").
- Unit tests `test_trajectory_validation` (its fake server lacks `.model`) and
  one `test_ik` reachability case.

Caution: `test_rack_insertion_system.py` rewrites the real
`calibration/pickup_transit.json` through `tools/cache_rack_poses.py` (keeping
a backup under `calibration/backups/`). `test_empty_pickup_system.py` rewrites
`docs/validation/pickup_payload_2026_12_07/attended_system.json`. Restore those
after running them unless the new values are intended.

## Remaining bottleneck

The stroke IK, timing and TCP checks are pure Python and now dominate (about
12 s each in the server). The same work runs several times faster offline: for
example, the TCP speed check took 1.5 s offline against 10–14 s in the server.
During planning, the motion server's main thread used about as much CPU as the
planning thread itself (20.9 s against 17.9 s). That main thread runs the rclpy
`spin_once` loop, which rebuilds its wait set in Python on every message. The
server has about 26 ROS entities and receives roughly 150–200 messages per
second (joint states, controller state and force status at about 50 Hz each).
Because of the interpreter lock, the planning thread gets well under half of
one core.

Options, not yet implemented:

- Vectorize `prepare_trajectory`'s per-interval bounds and rates check and the
  TCP speed check with numpy, like the corridor check. This gives the same
  results with far less interpreter work.
- Run these pure checks in worker processes, as the IK grid now does.
- Change the executor (for example rclpy's C++ `EventsExecutor`, or moving
  high-rate monitoring into another process). This affects Stop and hold
  callback handling, so it needs separate review.
