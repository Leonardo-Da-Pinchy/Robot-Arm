# Saved calibration and configuration files

| File | Contents and current meaning |
| --- | --- |
| `calibration/camera_optics.json` | Serial-bound, recorded D455 factory RGB/depth sensor extrinsics. Enabled; replaces ideal internal optical spacing/alignment in shared TF, while leaving physical mounting and empirical corrections unchanged. See [camera optics](camera_to_base_calibration.md). |
| `calibration/camera_extrinsics.json` | Rigid RGB camera pose in `base_link`. Being replaced by a hand-eye fit against the arm (`tools/hand_eye_calibration.py`, `method: hand_eye_apriltag`); until `apply` runs it still holds the 8 Dec grid-reference fit, which never tied the grid to the arm. Loads with the shared description at controlled startup. See [camera calibration](camera_to_base_calibration.md). |
| `calibration/arm.json` | Six servo IDs, encoder zeros, positive directions, saved raw/angular position limits, maximum velocities, serial/drive settings, captured endpoint/configuration observations and review history. Joint 5 alone uses confirmed multi-turn tracking. The persistent `calibration_confirmed: false` requires the normal guided zero handoff; do not flip it to bypass startup. |
| `calibration/table_plane.json` | Bare-face datum/verification, original 10 XYZ/contact-normal/joint-feedback samples, timestamps, model/zero/direction signature, selected fit mode/tolerance, fitted plane and residuals, scene role and activation. Current mean horizontal Z=−5.543838 mm; replaces the placeholder floor next launch. It does not calibrate the pen nib. |
| `calibration/platform_tags.yaml` | Square platform/IDs 16–23; same-face pairing, level orientation with continuous measured yaw and fitted-height planar translation, calibrated pair spacings and body datums for south 20/21 and east 22/23. See [platform tracking](platform_tracking.md). |
| `src/pinchy_description/config/fixtures_2026_12_08.json` | Six supplied standalone object URDFs/meshes, including the large mug, with provenance, source bounds and unverified physical object registration. |
| `calibration/grabber.json` | FS90 50 Hz PWM; grip 1800 µs for one second then PWM off; Release 1200 µs; bounds 1200–1800 µs, no slow ramp. No position/force feedback. |
| `src/pinchy_description/config/active_tool.json` | Active standard Sharpie, TCP attachment and December 6 V4 geometry reference (166.548 mm axial reach). `physical_tip_verified: false`: actual seating/spring displacement remains unmeasured. |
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

## Motor 6 encoder reference — December 7

Owner-supplied zero 2311 replaces 1288, with the same +1023 translation applied
to operating encoder endpoints: 2303–3439. Angular bounds and direction stay
unchanged. `encoder_reference_rebases` records provenance; old measured samples
remain historical, rather than being fabricated as new hardware captures.
[Audit/backup](validation/pen_pitch_rebase_2026_12_07/report.json). The prior table
profile requires review/reteaching because its signature includes the old zero.

December 7 follow-up: the owner confirmed retaining the unchanged table after
that reference correction. Its compatibility signature has now been updated
with [a guarded, backed-up migration](validation/pen_pitch_rebase_2026_12_07/table_preservation.json).
Raw measurements, fit and active state are unchanged; it validates and has loaded
in the live scene. This supersedes the re-teaching requirement for this specific
owner-confirmed reindex, without weakening checks for other calibration changes.

## December 7 effective reference and bounds-only table compatibility

Motor 6 now has zero 2311 and measured endpoints 2290–3432
(−1.845703125°…+98.525390625°). The original zero observation remains a historical
measurement; the calibration tool uses the effective reference when capturing
limits after a rebase. A stale historical zero can no longer widen a raw endpoint.
The accepted table still contains all ten original contacts and the same fit.
`tools/table_limit_compatibility.py` validates the old signature, unchanged geometry,
zeros/directions and fit before preserving it across limits-only saves; each actual
migration backs up the profile and records both signatures. Zero/direction/model
changes do not receive this exception.

Pickup qualification in `calibration/pickup.json` also records
`seating_probe_qualified` and `axial_support_verified`, currently false.
Per-pickup observations are separate reports under `~/.ros/pinchy_pickup/`;
they do not change tool length, table geometry or calibrated force thresholds.

### Owner-expanded arm travel — December 7

Joints 1–3 now use URDF position bounds: shoulder pan ±110°, shoulder lift ±100°,
elbow flex ±96.829867°. This only widens prior travel. Zeros/directions/speed and
joints 4–6 are unchanged; endpoint captures remain historical and do not qualify
the expanded travel physically. Raw bounds: 945–3449, 766–3042, 1147–3351.
The table compatibility signature was migrated with its original samples/fit
unchanged. [Backup and checks](validation/joints_1_3_urdf_limits_2026_12_07/report.json).

### Powered zero fine-tuning

December 7 owner acceptance after fine tuning: the owner explicitly confirmed
the existing table remains usable and deferred remeasurement. Its signature now
matches zeros 2214/1898/2246/2186/1748/2311 and the current saved bounds. The
original ten samples, fit, bare contact datum and active horizontal height
−5.543838 mm are unchanged. This records accepted reuse, not a new measurement;
future reference changes still trigger the standard signature check. See
[backup and validation](validation/table_owner_acceptance_2026_12_07/report.json).

The separate [fine tuner](fine_tuner.md) saves zero refinements in the existing
`calibration/arm.json`, with a timestamped `.fine-tuner-<time>.bak` preserving the
whole starting profile and regular per-save backups. It changes only selected
references/history and their bounds as described in that guide, with no EEPROM
writes. Developer tests did not change physical zeros. Review stale table/rack
references after an actual zero change.

### Pickup staging profile

`calibration/pickup_transit.json` stores the fixed six-joint rack staging posture
(joint 5 exactly zero) and 280 mm minimum staging height above the table. Departure
uses a checked joint transfer, with a 60 mm up / 50 mm inward retreat if needed;
it no longer traces a fixed-XY lift to that height. The profile also stores
60°/s / 180°/s² transfer defaults and six approach/drop joint endpoints for the
three holders. Cached endpoints are rechecked against the current model and
collision scene on each preview. Numerical nominal
TCP is (19.835,198.200,294.500) mm with horizontal pen. `physical_pose_verified`
remains false. This is a planning candidate, not new encoder/TCP/table calibration.
The setup window can save it; all actual staged paths remain checked per preview.
Approach records also store full 60 mm joint corridors, which are rechecked
against current geometry/collisions. `seating_offsets_m` gives explicit nominal
CAD fit offsets (+1 mm for slots 1/2, zero for slot 3), not measured force zeros.
The December 7 pen-collision correction re-signed the table only after a
collision-shape-only comparison; `table_plane.before-pen-collision-20261207.json.bak`
preserves the original, with contacts/fit/zeros/limits unchanged.

### Attended drop-return and runtime inventory

`calibration/rack_teaching.json` is created by the operator's first `pickup_teach`
Save. It stores top/middle/bottom measured joints, modeled TCP, timestamps,
stability/pressure observations, model/zero signature and per-holder planning
activation. It backs up prior files, rejects stale references and never qualifies
physical contact. Taught positions guide the straight pickup branch, while
drop-hole TFs remain nominal. See [terminal teaching](pickup_teaching.md).

`calibration/pickup_transit.json` also stores `drop_height_m: 0.03`: modeled
marker-tip clearance above its own hole opening, not the seated-nib datum.
The setup tool saves staging/drop settings separately from physical qualification.
Held-marker state and the attended session cursor are runtime-only in
`/pinchy_motion/status.pen_handling`; restarting starts Unknown. Servo command
acknowledgment is not identity/retention/drop confirmation. External command
counters/server restart invalidate state; the operator confirms actual inventory.
