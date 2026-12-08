# Automatic tabletop force controller validation

Scope: owner-requested approximate 3.41 V / provisional DF9-16 2 kg reference,
automatic contact acquisition and pressure correction for tabletop circle tests,
with editable travel-following tilt defaulting to 0°. No physical arm or PWM
motion was issued during this validation. The owner performs the IRL paper test.

## Implementation

The shared arm controller is now
`pinchy_force_controller/ForceTrajectoryController`, extending the installed Jazzy
JointTrajectoryController 4.43.1. One nominal action runs with a bounded normal
offset interpolated on a preview-checked continuous IK branch. There is no
per-ADC-sample action replacement or second hardware writer. Ordinary goals
continue through the base controller.

The typed sensor stream retains original monotonic acquisition timestamps and
binds hardware mode, session, profile and calibration identity. The 150 ms
controller watchdog does not depend on the Python JSON display observer.
Stop/cancel, raw overload, invalid/stale samples, hardware faults, travel and
joint-rate exhaustion retain powered hold and prevent automatic replay.
Successful completion waits for unload as well as nominal action completion.

## Checks

- Build of interfaces, controller, force monitor, bringup, motion and jobs passed.
  Existing Jazzy command-interface deprecation warnings remain.
- **90 focused Python tests passed**: force calibration/runtime, fresh ADC data,
  invalid samples, raw overload, logging of actual applied offset/phase, advisory
  study, narrow nib-only collision allowance, exact approach/stroke polynomial
  split, imported-circle automatic pressure persistence, point sets and both UIs,
  default-zero tilt geometry and save/load behavior.
- **5 C++ control-law tests passed**: correction sign, acquisition braking,
  contact-loss recovery, unload, stale samples, raw overload, bounded travel,
  missing-paper timeout and missed control deadline. Faults remain latched.
- **2 actual-controller mock system tests passed** with the production plugin,
  actual command interfaces and actual mock ADC node. A compliant-surface model
  responds to issued joint commands. Acquisition changes actual commands,
  pressure regulates, loss of contact pauses/reacquires/resumes, and normal
  completion unloads. Overload, invalid ADC input and raw action cancellation
  stop/hold and do not resume on signal recovery. Shared Stop and configuration
  clearing also pass. [Report](controller_result.json), [log](controller_mock.log).
- **The complete saved 100 mm tabletop circle passed** with calibrated mock
  limits, 0° tilt, the real MoveIt planner, 24,814 checked corridor states,
  modeled corrected surface speed within 4–18 mm/s, actual combined-controller
  commands and a mock compliant tabletop. Planning sent no movement. Execution
  acquired contact, traced while regulating, and unloaded back to nominal air
  height. Preview plus execution took 453.843 s in the system test.
  [Preview](circle_preview.json), [result](circle_result.json), [log](circle_mock.log).
- **2 generated-PTY hardware-driver tests passed**: Stop holds accepted targets
  under large feedback lag and allows a subsequent move; a hardware fault cannot
  report action success. These use an emulated serial bus, not the physical arm.
  [Emulator report](hardware_emulator_report.json).
- **Physical ADC read-only check passed**: 401/401 typed sample messages valid,
  maximum observed acquisition age 25.7 ms while planning tests were running.
  Repeated publication is distinguished from unique logged conversions in the
  [report](physical_sensor_check.json). No servo/PWM command was sent.

Reproduction from `robot_software/tools`, after sourcing ROS and `../install/setup.bash`:

```bash
QT_QPA_PLATFORM=offscreen python3 -m unittest -q test_force_control test_force_calibration_runtime test_force_monitor test_force_regulation test_pressure_policy test_job_operations test_nominal_paths test_pose_panel test_job_panel test_pen_tilt
PINCHY_TEST_DOMAIN=231 python3 -m unittest -v test_force_controller_system
PINCHY_TEST_DOMAIN=232 python3 -m unittest -v test_tabletop_force_system
python3 -m unittest -v test_ros_control.HardwarePipeline.test_05_stop_holds_command_with_large_feedback_lag_and_allows_next_move test_ros_control.HardwarePipeline.test_06_hardware_fault_prevents_success
../build/pinchy_force_controller/test_force_law --gtest_color=no
```

Use distinct `PINCHY_TEST_DOMAIN` values for simultaneous Cartesian fixtures;
those fixtures choose their own ROS domain and do not use a caller's
`ROS_DOMAIN_ID` as the fixture override.

During development a position-only telemetry array access was caught and fixed;
array access now respects the available state interfaces. A delayed JSON observer
was also found to reject valid acquisition samples after heavy planning. Preview
waits for an actually fresh sample without extending its age; active correction
uses the controller's direct typed-sample watchdog. All passing controller tests
above use the corrected implementation.

## Physical test scope

Readiness is for the owner to run the first tabletop test using the
[operator workflow](../../tabletop_force_testing.md). Approximate newtons are not
installed-load calibration. Pressure control currently uses provisional voltage
bands. Physical writing quality, sensor load path, compliance, real pressure
response and benefit of nonzero tilt remain to be observed on paper. General
curved-object pressure correction remains outside this tabletop implementation.
