# Simple fast pen handling — December 7

> Later real-run finding and correction: see the
> [full rack insertion investigation](../rack_insertion_2026_12_07/validation.md).
> The short descents below did not establish full insertion feasibility. The
> later revision fixes the pen collision model, preflights the whole corridor
> and combines the basic descent/contact into one step (nine rows).

The owner requested a simpler sequence with normal **60°/s / 180°/s²** joint
transfers and permitted combining/removing unnecessary phases. This revision
replaces the fixed-XY lift, separate leveling and repeated rack IK/OMPL planning.
Drawing-stroke timing/whole-path selection and hardware safety ownership remain.

| Check | Result |
| --- | --- |
| Joint cache, rate bounds, retreat and validation-scope tests | 8 passed |
| Handling state/order/extraction tests | 11 passed |
| Setup UI / probe event / replay tests | 23 passed |
| Transit geometry tests | 10 passed |
| Existing pickup execution/branch tests | 9 passed |
| Jobs panel | 11 passed |
| Full calibrated-mock simple stepper (zero start, return, stale/external command, sensor pickup) | 4 passed |
| Final transfer/return/order integration after duplicate-check removal | 3 passed |
| Complete-job staged pickup with the shared fast helpers | 1 passed |
| Motion/jobs build and `git diff --check` | Passed |

No physical motor, torque, PWM command or real application/window restart was
issued. Native **read-only** state-validity queries calculated and checked six
saved joint endpoints/paths: approach/drop for holders 1–3. Each slot's staging
transfer was checked in both directions. `rack_pose_setup.json` records results;
each successful endpoint took roughly 1.3–1.9 seconds in this one-time setup.
An earlier ad hoc setup attempt overflowed the query window and was stopped;
the saved setup tool uses a bounded four-request window with no hardware commands.

## Resulting behavior

- Bulk movement uses smooth bounded joint interpolation at the configured
  60°/s / 180°/s² limits, clipped to current robot limits. Tests check actual
  polynomial velocity/acceleration extrema rather than only UI values.
- Rack endpoints are stored joint angles. A matching cached pose requires no IK
  or OMPL; current FK target, bounds and interpolated collision states are checked.
  New obstacles cannot be bypassed by the pose cache.
- Departure is one joint-motion step. A suitable direct staging line stays
  above/inside the initial tip radius (1 mm validation tolerance). Otherwise a
  single bounded endpoint search makes a 60 mm up / 50 mm inward retreat, then
  connects to staging. There is no dense Cartesian up/level search.
- Simple Return is six rows, with the brief wait inside Release. Simple Pickup
  is ten rows: one touch, no default repeated/post-grip calibration, and baseline
  readings inside Touch/Extract. Optional detailed calibration remains.
- The same helpers are used by staged pickup in complete jobs. Existing legacy
  non-staged file semantics and continuous drawing-stroke requirements remain.

The full stepper integration included a 10 mm simulated sensor pickup with one
contact, baseline before contact/after extraction, grip/PWM-off, retention
confirmation and return to staging. It did not qualify the full nominal 60 mm
depth, actual marker acquisition, drop landing or real pressure thresholds.
The complete-job regression used a 15 mm air insertion. Both are software tests.

## Measured timing and practical limits

From the final calibrated-mock `measured_return.json`:

| Operation | Preview time | Commanded duration |
| --- | ---: | ---: |
| Saved drop-hover transfer | 3.875 s | 6.092 s |
| Release + pause | 0.274 s | 0.500 s |
| Return to staging | 3.743 s | 6.092 s |

The prior hover plan commanded 24.738 s (`prior_hover_plan.json`). The changed
joint endpoint/trajectory generation and removal of 10–20% scaling both contribute;
this is not an isolated microbenchmark of one mathematical change. Physical
speed/settling was not measured. Detailed collision checking still consumes
seconds on cold previews; there is no claim of instant/zero-compute planning.

Duplicate joint collision checking was removed only when the exact trajectory
was already checked **inside the same preview request** with its captured model
and scene. Composed proof requires every original part. Tests reject reuse across
request/model or with an unchecked component. Nothing is persisted/shared across
plans; final fresh model, scene and start checks still run. No collision sample
density, joint limit, drawing speed requirement, Stop or thermal guard was relaxed.

Physical force-sensitive phases retain existing pickup/pressure qualification.
Their slow insertion/probe settings are deliberately distinct from rack transfer
speed. No measured calibration, broader drawing/rack coverage or unattended
website tool-change qualification is inferred from these results.
