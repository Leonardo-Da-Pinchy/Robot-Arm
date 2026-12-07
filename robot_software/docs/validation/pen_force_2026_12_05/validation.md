# Installed pen sensor response — December 5, 2026

Owner manually pressed/released the installed pen while A0 at address 0x48 was
recorded: 600 samples over 30.007 seconds at nominal 20 Hz. No arm/grabber/PWM
command was issued. [Raw data](press_release.jsonl), [statistics](report.json).

Initial five-sample precheck was 3.4134–3.4159 V. During the manual test, voltage
fell to 1.99175 V and recovered to 3.42–3.45 V; a later smaller dip reached
2.95625 V. This is a clear electrical response consistent with the pull-up
sensor circuit. Manual presses did not align with the requested five-second
windows, so the window labels are elapsed time only, not verified load states.
No known force was applied and no newton calibration is claimed.

513 samples exceeded the configured nominal 3.3 V excitation. The existing
quality flags remain unchanged; confirm actual supply/A0 with a meter before
calibrating resistance or force. This test does not enable robot pressure control.
