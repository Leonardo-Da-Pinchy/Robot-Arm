# Pickup staging and stopped endpoint verification — December 7

The owner authorized software/preview development; the assistant did not command
physical motors, torque, PWM or restart the real application. Their live arm
remained in its existing session. One read-only MoveIt state-validity request
accepted the nominal staging configuration. This only checks modeled collision
at that point, not installed clearance or paths from arbitrary starts.

| Check | Result |
| --- | --- |
| Transit geometry/endpoint/aggregate-limit tests | 10 passed |
| Pickup setup/probe/replay/qualification tests | 18 passed |
| Motion panel | 7 passed |
| Jobs panel | 11 passed |
| Existing pickup branch/extraction tests | 9 passed |
| Cartesian path/timing regressions | 21 passed |
| Full calibrated mock staged air pickup | Passed |
| Ordered-job ROS regressions (order/Stop/overload/sensor loss) | 4 passed |
| Full nominal-depth preview study | Rejected atomically; coverage remains open |
| Motion/jobs package build | Passed |

The positive integration run used the current calibrated bounds and full shared
mock ROS/MoveIt/controller/grabber stack. It planned without moving, then executed
80.25 seconds of motion/actions: vertical lift, fixed joint staging, rack approach,
release, **15 mm air insertion**, one-second grab/PWM-off, exact extraction,
joint-line return. The final six joint values matched the configured staging pose;
wrist roll was exactly zero. See `staged_execution.json`. It did not synthesize a
physical contact qualification or claim the real pen can be acquired at that depth.

An initial full 60 mm nominal request stopped at a base/EE collision. New bounded
whole-insertion start selection was then added. The subsequent two-touch/post-grip
request still failed its full-depth insertion search (last continuation failure
at 62.6%). `full_depth_geometry.json` records that unsuccessful preview. The study
verified no mock motion occurred and no executable prefix was retained; its test
passing means atomic rejection was correct, not that full pickup was solved.

The screenshot's separate-operation failure is covered by a MoveIt-like route
with nonzero endpoint acceleration. Pickup pen-up routes now explicitly stop,
are retimed under existing joint limits, then have their changed interpolation
collision-checked. A one-point already-at-approach result becomes a stationary
hold. Drawing traces keep their original timing/derivative rules.

Transit tests check exact joint-line geometry, no wrist wrap shortcut, rejection
of a collision between valid endpoints, horizontal/rack-height staging, J5=0,
fixed-XY/orientation vertical lift, no lowering of a high tip, and fixed-tip
Cartesian leveling only after clearance. No free-space fallback replaces a
rejected joint line or a failed vertical lift.

The larger aggregate preview budget (12000 samples / 300 s) accommodates separate
motions and repeated probes; each dispatched goal still uses the original
3000-sample / 120-second cap. Tests check both distinctions and verify aggregate
validation still rejects joint-bound violations. Every interval is checked;
there is no downsampling or rate relaxation to fit the preview.

The GUI default joint-speed field is 60°/s in motion and jobs. Tests verify the
new default; absolute software caps, existing file values, startup settings and
slow pickup/probe speeds remain unchanged. Physical pickup and force profiles
remain unqualified; the physical checkbox does not bypass those gates.
