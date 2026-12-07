# Saved calibration and configuration files

| File | Contents and current meaning |
| --- | --- |
| `calibration/arm.json` | Six servo IDs, encoder zeros, positive directions, saved raw/angular position limits, maximum velocities, serial/drive settings, captured endpoint/configuration observations and review history. Joint 5 alone uses confirmed multi-turn tracking. The persistent `calibration_confirmed: false` requires the normal guided zero handoff; do not flip it to bypass startup. |
| `calibration/table_plane.json` | Bare-face datum/verification, original 10 XYZ/contact-normal/joint-feedback samples, timestamps, model/zero/direction signature, selected fit mode/tolerance, fitted plane and residuals, scene role and activation. Current mean horizontal Z=−5.543838 mm; replaces the placeholder floor next launch. It does not calibrate the pen nib. |
| `calibration/platform_tags.yaml` | Owner tag IDs/size, nominal CAD platform dimensions and tag offsets, fit-quality/freshness policy and visualization transform. `layout_verified: false`; camera-to-base calibration is still pending. |
| `calibration/grabber.json` | FS90 50 Hz PWM; grip 1800 µs for 3 seconds then PWM off; Release 1400 µs fully open for Plate 38/Key 1; bounds 1400–1800 µs, pulse slew 300 µs/s. No position/force feedback. |
| `src/pinchy_description/config/active_tool.json` | Active standard Sharpie, TCP attachment and December 4 V2 geometry reference (166.548 mm axial reach). `physical_tip_verified: false`: actual seating/spring displacement remains unmeasured. |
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

## December 4 base/rack/camera-only model migration

`calibration/table_plane.before-base-rack-20261204.json.bak` preserves the table
profile before the selective December 2 CAD import. A guarded offline migration
verified unchanged contact geometry, six-joint chain and saved zeros before
updating the active table profile's whole-model signature. Raw samples, fitted
plane, datum and activation are unchanged; `assembly_migration` records the audit.
No arm/grabber calibration or active-tool profile was changed. The existing
legacy `platform_tags.yaml` remains unchanged pending new square-platform tag
placement with the owner's existing IDs. [Import guide](assembly_2026_12_02.md).

## December 5 V2-hand model migration

The active model now uses the owner-authorized December 4 V2 / Plate 38 / Key 1
hand. Its new CAD Sharpie tip is separate from the unchanged (0,−87,18.8) mm
bare-face teaching datum. A guarded migration preserved the ten table samples,
fit, datum and activation while updating the whole-model signature. Backup:
`calibration/table_plane.before-hand-v2-20261205.json.bak`. No joint/grabber
calibration values changed. [Current hand and validation](hand_v2_integration.md).

## Pressure and pickup profiles

`calibration/pressure.json` stores provisional voltage bands, filtering/debounce,
sample freshness and bounded axial advice parameters. `hardware_qualified:false`
is retained; no measured force or automatic motor correction is implied.
`calibration/pickup.json` stores the installed-pickup qualification gate, matching
model hash and maximum insertion/speed; empty/loaded collision and contact-stop
qualification are currently false. Downloaded jobs cannot set these gates.
See [configuration and operation details](force_runtime_and_ordered_jobs.md).
