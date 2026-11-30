# Free-drive relock recovery and integrated zero confirmation — 2026-11-29

## Observed physical-session failure

The archived owner logs show successful torque release, followed by End reaching
current-pose preload/relock and failing `Unexpected servo torque state`. Subsequent
End attempts fail the four healthy stationary samples requirement. The controller
pause/adopt/repause handshake completed; this is a driver-stage failure.

The old generic error does not establish which motor mismatched or whether the
mismatch occurred before or after enabling. Code inspection identified a recovery
hole: preload/off verification occurred outside the cleanup block. A failure there
could leave inconsistent torque states, preventing healthy torque-off feedback and
blocking retries. This is a confirmed recovery defect, not proof of the original
firmware mismatch cause.

## Changes verified

Each motor's captured current-position goal is staged and read back before its
explicit enable. Exact torque-state verification allows up to 150 ms for readback
settling; other health checks remain active. Every failed free-drive transition
attempts and verifies all six torque-off states, reports any unconfirmed axis,
and leaves retry under operator control. Normal powered fault handling is unchanged.
Errors identify motor ID and expected/observed torque states.

Zero verification now occurs inside the zeroing dashboard with a bold Enter
confirmation banner, ongoing feedback/health monitoring, and abort support. Plain
startup uses the same explicit Enter decision. Wide-range session handoff requires
that confirmation; queued Enter input cannot confirm it accidentally.

## Results

- Hardware package build: passed (`build.txt`).
- C++ driver/health tests: 33 passed (`hardware-tests.txt`). The expanded relock
  regression covers refused enable, verified full rollback, successful retry,
  delayed torque readback, and goal-write activation at the captured pose.
- Startup/zero/wrist unit tests: 39 passed (`startup-unit-tests.txt`), including
  full simulated dashboard zeroing, Enter/abort and confirmation without new goals.
- ROS free-drive system tests: 5 passed (`free-system.txt`), using generated PTYs
  and the actual ROS controller/hardware stack, including both UI entry points.
- ROS native wide-wrist relock test: 1 passed (`wide-system.txt`).

System reports and emulator reports are archived alongside these results. Source
hashes identify the tested implementation. The final C++ rebuild added delayed
readback test coverage; production driver code was unchanged after the ROS tests.

No physical motor commands, torque changes or firmware writes were issued for
this follow-up. Physical relock still needs an attended test after restarting the
motion/jobs session to load the rebuilt hardware library. Simulated tests do not
establish physical success.
