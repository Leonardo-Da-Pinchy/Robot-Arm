# Slow grabber commands / open-hand endpoint investigation

December 4, 2026. The owner identified the installed mechanism as the newer
open-frame hand and reported the old Release command driving into a travel stop.
This supersedes treating all observed return motion as passive rebound after
PWM removal. Drive access required Google sign-in; local December 2 assembly/key
pictures and primary servo/interface references informed the investigation.
[Detailed findings and sources](../../grabber_open_hand_troubleshooting.md).

## Implemented

One optional pulse-slew field, timer-driven interpolation in the existing owner,
progress/target status and GUI display. No second writer, GPIO bit-banging or
carrier-frequency change. PWM Off is immediate. Faults freeze ramp progression
and retain any timed-grab cutoff. Stalled callbacks cannot jump the full remaining
ramp or extend the maximum five-second timed-grab powered interval. Missing
previous PWM reference permits only a direct explicit initial command; remembered
PWM is not physical angle feedback and initial acquisition is not speed-qualified.

Active profile: 1200–1800 µs envelope, 1800 Grab, **Release null**, 300 µs/s slew,
original one-second post-ramp timed-grab cutoff. Backup:
`calibration/grabber.before-open-hand-slew-20261204.json.bak`.
No replacement physical endpoint or indefinite powered-grip policy was invented.

## Validation

**37 checks passed:** 9 virtual-clock ramp tests, 17 existing grabber/PWM tests,
6 offscreen Qt/ROS panel tests and 5 existing isolated ROS system checks.
Panel tests include actual mock service/timer progress and interruption by PWM Off.
Timed Grab tests cover partial failure, delayed update, no reopening command,
no replay after disable, fault interruption and rejection of too-slow timed grabs.

```bash
python3 tools/test_grabber_slew.py
python3 tools/test_grabber.py
QT_QPA_PLATFORM=offscreen python3 tools/test_grabber_panel.py
QT_QPA_PLATFORM=offscreen python3 tools/test_grabber_system.py
```

Package build and Python syntax checks passed. Existing system tests use
MockPWM only. [Panel log](panel_tests.log), [system log](system_tests.log).

## Live application reload without motion

The existing standalone server and panel were reloaded after checking that PWM
was disabled and closing the old command window. Launcher IDs after reload:
server **179469**, GUI **179470**; current server PID is also stored in
`/tmp/pinchy-standalone-grabber.pid`. PWM readback before and immediately after
reload was identical: `enable=0`, `period=20000000`, `duty_cycle=1800000`.
A read-only ROS status check confirmed hardware mode, Release unconfigured,
300 µs/s rate, no pending ramp and PWM disabled. No Grab/Release/Pulse command
was sent to the physical servo. The arm stack and URDF were not restarted/changed.

Physical endpoint calibration, observed slow shaft motion, loaded holding and
actual cause of any unloaded hunting/bounce remain unverified. Software tests
cannot distinguish a wrong endpoint/key index from supply/servo feedback faults.
