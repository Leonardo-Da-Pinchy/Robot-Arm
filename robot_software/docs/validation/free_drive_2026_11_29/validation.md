# Explicit free-drive validation

All motor tests use generated PTYs, not physical serial devices. No physical
motors or auxiliary PWM were commanded. Existing uncommitted work is preserved.

## Passing checks

- Four affected ROS packages built: [build](free-drive-build.txt). The existing
  hardware-interface `on_init` deprecation warning remains. The new hardware
  test was then built: [test build](free-drive-hardware-test-build.txt).
- **31** C++ hardware/calibration tests passed: [log](free-drive-hardware-tests.txt),
  [XML](free-drive-hardware-tests.xml). The new PTY test rejects release without
  pause, verifies all torques off, blocks stale goals, rejects out-of-range manual
  feedback/relock, and explicitly relocks at the moved measured pose. Existing
  powered-fault/thermal, rate, startup and zero-hold-adoption tests still pass.
- **18** application/startup-contract, offscreen job-panel and ROS grabber tests
  passed: [log](free-drive-ui-regressions.txt).
- **3** focused tests passed: [log](free-drive-system-tests.txt). Real ROS control,
  adapter, planner and both Qt application windows operate on a generated PTY.
  Start from the pose window, hand-displace the simulated encoder, End from the
  job window, and verify the new pose is retained. Planning and ordinary Stop
  reject in free drive. A simulated thermal fault rejects End until cool/healthy
  and explicitly retried. Tests also cover late replies after timeout, paused
  Start retry, faulted End availability and disabled normal-mock buttons.
  [Report](free_drive_report.json), [bus trace](free_drive_emulator_report.json).
  For each motor, enable/disable history is `[1,0,1,0,1,0,0]`: startup,
  two explicit release/relock pairs, then shutdown releases. There is no torque
  enable during the failed hot relock and no EEPROM writes.
- **2** existing full ROS/controller/generated-PTY powered Stop/replan and
  temperature-hold/recovery regressions passed:
  [log](free-drive-powered-regressions.txt).
- **1** installed product-launch test passed, including mock Grab/Release and
  complete four-step job preview/execution:
  [log](free-drive-job-regression.txt), [report](job_launch_report.json).

These groups total **55 passing tests**. Source versions are recorded in
[source_sha256.json](source_sha256.json). `git diff --check` also passes.

## Limits and a failed stress run

A parallel multi-stack run failed during setup after a PTY serial transaction
timeout, which correctly latched the existing powered HOLD before free drive
was tested. The setup failure is retained in
[failure log](free-drive-parallel-startup-failure.txt). The final focused run was
performed alone and passed with the normal timeouts/safety thresholds unchanged.
The failed run's MoveIt process also emitted a shutdown-time destructor crash;
this is not evidence of a free-drive runtime failure or a resolved teardown issue.

Physical gravity support, effort to backdrive the actual gearboxes, holding
accuracy, current/thermal behavior at the new pose and changed mechanical wrist
travel remain unqualified. Normal mock hardware cannot simulate torque release;
use the PTY test for the full handshake. Table-plane capture/fitting remains an
on-demand design proposal, not an implemented calibration executable.
