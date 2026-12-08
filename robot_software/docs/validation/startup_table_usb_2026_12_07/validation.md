# Startup / table / USB diagnosis — December 7

Read-only process, kernel, source and ROS-status inspection. [Report](report.json),
[free-drive log](motion.log). Exactly one physical controller was found; no
website bridge or competing serial writer was found. The controller retained
fd 27 to `/dev/ttyACM0 (deleted)` after the kernel recorded a USB disconnect at
00:55:28 and reconnect as ttyACM1 at 00:55:30. This explains the live serial-input-
flush fault and why its last joint state is not a current encoder measurement.

Before the USB loss, three End free drive attempts were refused because four
healthy stationary samples were not available. The logs lack per-joint/counter
measurements for those instants; their exact cause cannot be assigned. The
last published pen_pitch reading was −1.582°, below its −0.703° command limit;
a measured-pose relock cannot authorize an out-of-range command. It is not a
fresh physical measurement after USB loss. No limits were changed.

The free-drive Python and hardware-driver sources are unchanged from their
November 29 versions; the December 6 website work did not modify those files.
This does not identify why the physical USB disconnected (cable/power/hub cause
is unmeasured). Do not infer an encoder calibration reset from the transport fault.

The table signature mismatch was separately resolved at the owner's explicit
request to retain the unchanged table after EE/motor-6 reference reindexing.
All ten contacts, fit, datum and activation were preserved; only compatibility
signature/audit metadata changed, with a backup and strict validation.
[Table audit](../pen_pitch_rebase_2026_12_07/table_preservation.json). The live
motion server subsequently loaded the calibrated horizontal table Z=−5.544 mm;
its only reported readiness block was the serial/free-drive safety fault.

No arm, PWM or torque command, live shutdown, relock or restart was performed.
The stale serial session requires an operator-controlled normal shutdown/startup
with the arm supported, preserving the confirmed-zero wrist-roll anchor rather
than silently hot-reopening the port and resuming an old trajectory.
