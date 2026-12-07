# Standalone grabber GUI — December 4, 2026

Added `ros2 run pinchy_grabber grabber_panel --hardware`: a service-only Qt client
of the existing `/pinchy_grabber/command` and `/pinchy_grabber/status` interfaces.
It starts no PWM owner/server and sends no startup or close command. Existing
server bounds, mode confirmation, arm interlocks and timed grip remain authoritative.

Grab, Release and PWM Off buttons plus a custom pulse field/explicit Hold pulse
are available. Editing the pulse is inert. Bounds follow server status. Movement
is disabled when stale, mode-mismatched, pending or interlocked; PWM Off remains
available on a matching discovered server even while status is stale, an arm
interlock blocks movement or pulse bounds are unavailable after a backend error.
Release/custom hold remain continuous by design; closing the UI leaves output
unchanged. The window labels these semantics and reports service rejection/errors.

Package built and installed entry-point `--help` succeeded. All **10 checks**
passed: five new offscreen Qt/live-ROS tests using MockPWM on isolated domain 218,
and five existing grabber system regressions on domain 214. New tests cover
inert startup/editing, bounded controls, complete timed grab → automatic off,
release/custom pulse/disable, mode/stale/interlock inhibition, backend-error
PWM-off availability and closing without an unintended output command.

[New test log](panel_tests.log), [rendered window](panel.png).
The existing suite's artifacts are `/tmp/grabber-mock-tests-dv6r6loy/`.
No physical servo, arm, ADC or GPIO was commanded; no live server was restarted.
The GUI was tested offscreen, not attached to physical hardware during validation.
