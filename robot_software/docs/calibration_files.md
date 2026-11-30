# Saved calibration and configuration files

| File | Contents and current meaning |
| --- | --- |
| `calibration/arm.json` | Six servo IDs, encoder zeros, positive directions, saved raw/angular position limits, maximum velocities, serial/drive settings, captured endpoint/configuration observations and review history. Joint 5 alone uses confirmed multi-turn tracking. The persistent `calibration_confirmed: false` requires the normal guided zero handoff; do not flip it to bypass startup. |
| `calibration/table_plane.json` | Bare-face datum/verification, original 10 XYZ/contact-normal/joint-feedback samples, timestamps, model/zero/direction signature, selected fit mode/tolerance, fitted plane and residuals, scene role and activation. Current mean horizontal Z=−5.543838 mm; replaces the placeholder floor next launch. It does not calibrate the pen nib. |
| `calibration/grabber.json` | FS90 50 Hz PWM; release 1200 µs, grip 1800 µs; grip for 1 second then disable PWM. No position/force feedback. |
| `src/pinchy_description/config/active_tool.json` | Active standard Sharpie, TCP attachment and CAD geometry reference. `physical_tip_verified: false`: actual seating/spring displacement remains unmeasured. |
| `src/pinchy_description/config/joint_limit_overrides.json` | Mandatory bounded wrist-roll ±200° CAD override, applied on imports. It changes joint 5 only. |
| `src/pinchy_description/config/startup_policy.json` | Per-joint zero settling tolerance. Startup's capture window is separately ±120°, clipped to saved/CAD bounds. |
| `calibration/*.bak`, `calibration/backups/` | Prior configurations/captures for recovery and comparison; launchers do not use these as the active calibration. |
| `calibration/wrist_multiturn_before_20261129T234714Z.json` | Before-change wrist firmware/configuration snapshot, not an active command profile. |

Guided startup creates a temporary `/tmp/pinchy-zero-handoff-*/session.json`
profile with current confirmed zero anchoring, handoff token and reviewed settings;
it is removed after the session and does not overwrite saved mechanical zeros.
`/tmp/pinchy-arm-startup.jsonl` and the ROS log directory hold session diagnostics,
not calibration authority.

There is no measured force-calibration profile (`calibration/df9_16.json`) yet.
The ADS1115 standalone script reports ADC readings and derived resistance; physical
force requires known-load calibration of the connected sensor/divider. The saved
camera inspection report records factory/CAD frame analysis, not measured
camera-to-base registration. Neither was calibrated by teaching this table.

## Joint 6 and wrist-roll verification

Servo ID 6 is **pen_pitch**: saved zero 1288, direction +1, raw allowed commands
1280…2416, equivalent to −0.703125°…+99.140625°. CAD allows −3°…+100°; saved bounds
are narrower. It remains single-turn and is never normalized/wrapped into a
full-turn command. Manual endpoint observations are recorded November 14.

Servo ID 5 is **wrist_roll**, bounded −200°…+200°, confirmed zero-anchored with
native multi-turn feedback and independent continuity validation. Its new full
physical travel remains unqualified. Other joint limits were not expanded.

The adapter validates **all six** requested positions before issuing any grouped
goal write. Out-of-range/NaN/full-turn pen-pitch requests latch a powered hold,
send no new goals to any servo, and cannot resume automatically. Existing
feedback bounds, controller trajectory checks and model limits are also retained.
Measurement tolerance is up to 10 encoder ticks (~0.879°) for deadband/quantization;
command bounds are strict. This tolerance is not extra permitted command travel.

These are host software protections, not evidence that the servo's own firmware
has the same narrow stops. Simulation cannot certify mechanical clearance,
incorrect zeros, seating, overshoot, cable damage or independent writers. Full
physical safety needs attended verification with the actual assembly. Do not
represent software/PTy tests as physical endpoint sweeps. See
[verification evidence](validation/horizontal_table_joint_limits_2026_11_29/validation.md)
and [wrist range/anchoring requirements](wrist_roll_400_degrees.md).
