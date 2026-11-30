# Explicit free drive in the motion and job windows

Both full application windows have **Start free drive** and **End free drive**.
This is torque-off positioning of all six arm joints, not powered gravity
compensation. Support the arm before Start and until End confirms a powered
hold. The auxiliary grabber is independent.
Its timed PWM cutoff still runs; new grip/release commands keep their existing
arm-readiness interlock.

1. Stop planning/execution first. Start asks for support confirmation, clears
   previews and obtains a fresh paused-controller acknowledgement.
2. The existing hardware adapter checks healthy, stationary feedback, releases
   all six torques and verifies them off. Encoder/health reads continue, but
   controller goal writes are suppressed. Planning/execution and ordinary
   powered Stop/recovery cannot restart the arm in this mode.
3. Position within verified mechanical/cable travel. Software cannot restrain
   an unpowered arm. Wrist-roll winding is tracked within its confirmed-zero
   ±200° envelope; other joints remain non-wrapping. Cable clearance remains
   a physical constraint.
4. Hold still and press End. The gateway replaces the abandoned trajectory with
   a hold at actual feedback. With hardware still torque-off and all motor
   goal writes suppressed, JTC briefly runs to adopt that replacement reference,
   then pauses again with a fresh acknowledgement. The adapter checks healthy,
   stationary feedback and strict bounds. For each axis it checks the current
   position, stages and reads back that current-pose target, then explicitly
   enables that axis. This avoids relying on every servo staying off after a
   goal write; only captured-pose targets are used. After acknowledgement JTC unpauses normally.
   There is no return to zero or the old trajectory.

If End rejects because of motion, bounds or health, keep supporting the arm,
correct the cause and retry End. A free-drive fault never automatically enables
torque. Any failed transition attempts to return **all six** joints to torque-off and
verifies readback. If release cannot be confirmed, the response names the
problem; keep supporting the arm. When off is confirmed, hold still for fresh
healthy samples and retry End. Torque verification allows a bounded 150 ms
settling interval but still requires the exact requested state, with normal
health checks active. Errors now include motor ID and expected/observed torque.
Existing powered Stop/thermal/fault behavior outside free drive is unchanged.

Closing a window does not automatically relock. Another window on the same ROS
domain can issue End. Hardware shutdown retains its existing torque-off behavior.
A running driver needs a normal session restart to load this new service;
reopening only the GUI does not update the loaded hardware plugin.

The GUI calls `/pinchy_motion/free_drive` (`std_srvs/SetBool`, true Start,
false End). The gateway owns the operation lock and controller handshake; the
existing adapter alone owns the servo bus and `/arm_safety/free_drive`.
Direct adapter calls do not replace the gateway's trajectory handoff. Status
uses `/arm_safety/status`: `READY`, `FREE_DRIVE: ...`, `FREE_DRIVE_FAULT: ...`.
Normal mock hardware has no torque service; buttons are disabled there. Full
behavior is tested with the real driver and generated-PTY servo emulator.

Table teaching is a separate **on-demand** tool opened by **Table plane…**,
not a startup popup. Free drive provides positioning, not automatic contact
detection. See [table teaching](table_plane_calibration.md).

## Tabs, angle wrapping and wider travel

The owner identified wrist-roll/joint-six-holder tabs blocking travel. These
assembly stops are separate from the encoder. The
[supplier documentation](https://docs.waveshare.com/ST3215_Servo) lists a
360-degree magnetic encoder, 0–4095 position scale and no internal mechanical
angle limit. Removing tabs does not prove assembly/cable clearance for a full
revolution.

Angles separated by 360 degrees represent the same orientation: a signed display
can show +181 as -179. After tab removal the owner authorized tracked wrist-roll
travel of **−200°…+200°**. The bounded driver now unwraps modulo readings from
confirmed startup zero and checks native multi-turn absolute feedback/commands.
It does not normalize a +200° command into −160°. See the mandatory
[wrist override and firmware setup](wrist_roll_400_degrees.md).

Zeroing/startup, physical winding, cable clearance and model changes must be
reviewed together. Software limits cannot physically prevent cable twisting
while torque is off. The software detects out-of-range/ambiguous winding and
blocks automatic relock; it cannot restrain manual movement.

The earlier statement that wrapping was unsupported is superseded by that
explicit owner-authorized wrist-only update. Other joints remain non-wrapping.

See [mock/PTY and regression evidence](validation/free_drive_2026_11_29/validation.md).

The relock adoption/pause phase changes are serialized to prevent acceptance
and feedback callbacks from reversing the intended scaling order. Current
phase and free-drive fault reasons are visible in both windows. See the
[relock correction and forced-order regressions](validation/wrist_plane_2026_11_29/validation.md).
