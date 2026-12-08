# Pickup setup verification — December 7

Implemented the companion setup window, axial RViz markers and model replay,
bounded repeated seating checks and optional supported post-grip check, through
the existing ordered-job gateway. No physical motor, torque or PWM command was
sent. Existing uncommitted website/drawing work was preserved.

| Check | Result |
| --- | --- |
| New setup/probe/event/qualification/replay tests | 18 passed |
| Existing pickup branch/extraction tests | 9 passed |
| Ordered operation manifests | 10 passed |
| Job panel | 11 passed |
| Job files | 6 passed |
| Calibration/table compatibility | 31 passed |
| Full isolated mock ROS ordered jobs | 4 passed |
| `colcon build --symlink-install --packages-select pinchy_motion` | Passed |
| `git diff --check` | Passed |

The new tests exercise contact-clear holding, contact that fails to clear,
external Stop during hold, unexpected contact before the probe corridor,
repeatability failures, post-grip shift, no movement on opening/editing, and
RViz replay without an execution action. The actual planner's unqualified
physical branch is tested with deterministic synthetic motion: it publishes a
preview but retains no executable token. These are software tests, not physical
contact calibration or a complete rack pickup execution test.

The four full ROS tests cover ordered release/stroke/grip/wait execution,
cancellation before a later grip, overload, and sensor-process loss. Initial
runs rejected the first jobs because the test's grabber was discovered by the
test client before the gateway. The fixture now allows two seconds for DDS
discovery; production freshness/health requirements were not relaxed.

Read-only live inspection confirmed READY, six `pickup_setup` markers in
`base_link`, and the unchanged accepted horizontal table active at −5.544 mm.
The real application subsequently closed. At their request the setup
window and RViz were reopened using a separate **mock domain 216**, current saved
joint limits and mock grabber/ADC only. Screenshots record the visible windows.
No real startup/zeroing sequence was launched by the assistant.

The table's original ten contacts/fit were retained. A stale pre-rebase zero
observation had incorrectly widened motor-6 raw bounds during range review;
the effective-zero regression and raw endpoint repair preserve zero 2311 and
the owner's measured endpoints 2290–3432. Guarded limits-only compatibility
allows this table to reload while still rejecting geometry/reference changes.

Physical pickup qualification remains false. A limited numerical approach
search found candidates for holders 2 and 3, none for holder 1 in its finite
budget. This did not validate complete collision-checked pickup trajectories,
installed pen/rack alignment, stopping travel, retention or pressure calibration.
No automatic TCP correction or continuous drawing-force correction was added.

The displayed holder-1 plan was also rejected in the calibrated mock: the
diagnostic wider-model candidate required shoulder pan −98.9° (saved minimum
−96.7°) and wrist flex +91.5° (saved maximum +91.2°). This is not an executable
plan or proof that no other solution exists. Saved/CAD limits were not widened.
