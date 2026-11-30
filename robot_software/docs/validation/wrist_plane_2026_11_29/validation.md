# Wrist unwrap, on-demand table tool and free-drive relock correction

All trajectory/free-drive/range tests use mocks or generated motor PTYs. The
only physical writes were the owner-required ID 5 multi-turn absolute firmware
configuration, with every motor verified torque-off. No physical goal, speed,
torque-enable or release command was sent. No actual table plane was fabricated.

## Results

- Six affected ROS packages built: [build](wrist-plane-final-build.txt). The
  final encoder-continuity latch was rebuilt separately:
  [build](wrist-plane-continuity-build.txt). The existing deprecated `on_init`
  API warning remains.
- **33 C++ tests passed**, including signed native goals across both seams,
  inward quantization at ±200°, loss/ambiguity latching requiring explicit new
  anchoring, and existing calibration, powered fault, thermal, rate and zero-hold
  adoption behavior: [hardware tests](wrist-plane-cpp-tests.txt).
- **74 unit/UI checks passed**, including forced concurrent callback ordering,
  late replies, startup ±120° clipping, nearby native-zero anchoring, model
  reproducibility/override, table-fit rejection, profile signatures and portable
  examples: [unit tests](wrist-plane-final-units.txt).
- **27 legacy calibration tests passed**:
  [calibration regressions](wrist-plane-calibration-regressions.txt).
  **6 shared-layout/geometry/powered-hold checks passed**:
  [layout/hold tests](wrist-plane-layout-hold-tests.txt).
- Both installed physical startup wrappers were tested with generated PTYs,
  preserving guided powered handoff into motion and job applications:
  [2 integration tests](wrist-plane-startup-integration.txt).
- A **full ROS native-multi-turn test** used simulated pre-existing confirmed
  zero holds, the real adapter, JTC and planning gateway. Torque-off manual
  samples crossed both seams and relocked at −199.95117° and +199.95117° without
  branch normalization or old-goal replay. The exact ±200° requested caps round
  inward by less than one encoder tick. No EEPROM writes occurred on the
  generated bus: [test](wrist-plane-wide-system.txt),
  [report](wide_wrist_report.json), [bus](wide_wrist_bus.json).
- **Two consecutive full free-drive runs passed (5 tests each)**, including both
  Qt windows, moved-pose relock, hot relock rejection/retry, a deterministic
  concurrent-callback test, and late-response inhibition:
  [run 1](wrist-plane-free-drive-system.txt),
  [run 2](wrist-plane-free-drive-repeat.txt), [report](free_drive_report.json),
  [bus](free_drive_bus.json).
- **5 table tests passed**, including opening only on request, actual joint
  feedback capture using the face offset instead of the nib, fitting/preview,
  save/load, explicit shared scene activation and old-token rejection:
  [tests](wrist-plane-table-system.txt), [report](table_report.json).
- Complete installed mock job preview and execution passed:
  [test](wrist-plane-job-regression.txt), [report](job_report.json).

Source hashes are in [source_sha256.json](source_sha256.json).
`git diff --check` passes. Counts above are separate suites/runs and include
some overlapping coverage; they are not a count of unique test definitions.

## Physical configuration-only evidence

[Before](wrist-physical-readonly-preflight.json) verifies all six torques off.
[Configuration readback](wrist-physical-configuration.json) records wrist maximum
native limit 4095→0 and phase 12→28 (bit 4 only), mode 0 and resolution 1 retained,
homing offset 85 unchanged, position 1747 unchanged and EEPROM relocked. The
guarded tool made no motor goals or torque commands. The
[final read-only preflight](wrist-physical-final-preflight.json) passes the actual
saved hardware baseline, confirms all torques still off and shows only ordinary
one-tick unloaded readback variation. Physical traversal remains unqualified.

## Free-drive lockup evidence and correction

The [owner's session](owner_relock_session.log) had scaling 0 followed by three
accepted hold goals without scaling 1, and no recorded servo Safety HOLD. Its
logging did not identify the internal stalled phase. The replacement handoff
now lets JTC adopt a new hold while hardware remains torque-off, then obtains a
fresh pause acknowledgement before enabling torque.

A repeated test additionally exposed a concrete callback race in that revised
handoff: feedback published the relock pause before the acceptance callback
published its adoption resume, leaving the final scaling at 1 while awaiting
pause. See [pre-fix phase trace](relock_race_before_serialization.log).
Reentrant-lock serialization and publication ordering now prevent that race;
a regression forces concurrent feedback at exactly that point. Failures
reassert pause, retain explicit recovery requirements and expose phase/fault
details in the UI/logs. No safety timing/temperature thresholds were loosened.

The PTY emulator was extended to represent signed multi-turn feedback instead
of clamping all simulated reads to 0–4095. Its earlier one-turn-only behavior
correctly triggered the new continuity guard; the final wide test uses the
documented native format.

The actual physical relock still needs operator confirmation. Table-contact
datum, spring seating, physical fit quality, actual nib accuracy and complete
drawing coverage remain unqualified. The CAD face candidate requires explicit
operator verification; no physical table profile has been saved by these tests.
