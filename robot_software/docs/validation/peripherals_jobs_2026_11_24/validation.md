# November 24 peripheral, job and assembly validation

Prior work was committed as `6dcb6dc` before these changes. New work is retained
in the working tree. Initial software validation used mock/PTY hardware only.
Later owner-authorized tests configured pinmux/clock and commanded the physical
grabber; unloaded movement and sustained PWM passed, but loaded holds at 1700
and 1800 µs overheated. Output is now disabled and Grab remains unset.
No six-axis arm motor was commanded.

## Executed checks

| Check | Result and scope |
| --- | --- |
| Focused policy/protocol/IK/path/range/UI regressions | 61 passed; includes mocked sysfs/I2C, strict pulse policy, calibration validity, job schema, complete-stroke timing and IK. |
| Final model/files/UI/connect regressions | 26 passed; seven current model tests, portable installed square files and terminal setup included. |
| Independent kinematics | 107 configurations agree with MuJoCo to <4e−15 m on the preserved chain; historical CAD 4 tip compared as its explicit historical attachment. New nominal frames checked separately against supplied URDF. |
| Four-step job on mock | Four system cases passed: complete plan/execute/status, failed later step rejection, scene change/cancel/replay, offscreen window full execution. |
| Four-step job on real driver / generated PTY | Same four cases passed; serial port is generated, not the physical USB adapter. |
| Saved physical joint ranges / generated PTY | Additional complete job plan/execute/replay test passed with saved bounds/directions and emulator-relative zeros. |
| Final separate job window | Full mock preview/execute passed after completion display fix; screenshot retained. |
| Installed product launch + grabber | Passed using saved-limit mock, installed eight-step square, no startup output and Grab/Release through the window to mock PWM. |
| Grabber ROS/CLI | Two integration cases passed; wrong-mode/interlock rejection, persistence after client exit and explicit disable. All PWM mocked. |
| Shared real-driver safety / PTY | Three passed: command-preserving Stop under lag/recovery, hardware-fault success rejection, late-subscriber telemetry. |
| ADS1115 mock CLI | Raw/voltage/resistance output passes; force remains null without calibration. |
| Hardware inventory | Read-only Jetson pin mapping/access and connected D455 factory-extrinsics queries succeeded; no camera stream started. |
| Physical ADS1115 address 0x48 | After wiring, communication/conversions passed; latest status plus ten readings passed. Earlier NACK is historical. The force sensor remains disconnected, so force response/calibration are untested. |
| Updated model generation | Deterministic; all dated source hashes checked and original six joint mappings/ranges preserved. |
| Raised robot geometry | Full circle and eight-step square job previews pass at strict normal and 4–18 mm/s. The entire eight-step square also executed successfully on the saved-limit mock controller (315.9 s test, including planning). Physical riser/contact unqualified. |

Build log, individual suite summaries, job reports, screenshot and source hashes
are retained beside this document. Dated assembly inputs, camera transforms,
28-row height/tool analysis and raised-geometry reports are in
[the assembly evidence](../assembly_2026_11_24/).

## Reproduce

From `robot_software/`, source ROS and `install/setup.bash` after building:

```bash
colcon build --symlink-install --packages-select pinchy_description pinchy_moveit_config pinchy_motion_interfaces pinchy_motion pinchy_grabber pinchy_jobs
QT_QPA_PLATFORM=offscreen PYTHONPATH=tools:$PYTHONPATH python3 -m unittest test_grabber test_force_sensor test_job_files test_job_panel test_ik test_paths test_speed_range
QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s tools -p test_jobs_system.py
QT_QPA_PLATFORM=offscreen PINCHY_JOB_TEST_EMULATED=1 python3 -m unittest discover -s tools -p test_jobs_system.py
QT_QPA_PLATFORM=offscreen PINCHY_JOB_TEST_EMULATED=1 PINCHY_TEST_SAVED_LIMITS=1 PYTHONPATH=tools:$PYTHONPATH python3 -m unittest test_jobs_system.JobSystem.test_01_complete_preview_execution_single_use_and_status
QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s tools -p test_job_launch.py
python3 -m unittest discover -s tools -p test_grabber_system.py
QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s tools -p test_raised_square_job.py
```

Independent CAD validation uses the optional pinned requirements in
`src/pinchy_description/cad/cad4/validation_requirements.txt`; install them in
an isolated environment, not the arm's control environment. The validation run
used a disposable `/tmp` dependency directory.

## Physical and product boundaries

PWM pinmux requires root boot configuration/reboot and physical waveform checks;
actual grab/release widths remain unset. Source CAD contains no pulse calibration.
ADS force conversion requires measured assembled-load calibration. Jaw sweep,
actual pen seating/spring deflection, finished load and camera/base/object
registration remain unqualified. Kernel PWM persistence is not a mechanical
latch or a guarantee through power loss/reboot.

The local executor accepts explicit point-set jobs. SVG import, HTTPS queue and
persistent remote acknowledgments, AprilTag pose validation/registration and
contact drawing are not implemented by this change. Step 12 remains open:
passing tested complete paths is not arbitrary drawing/normal coverage.

## Connected-hardware follow-up

After wiring, the ADC now acknowledges bus 7/address 0x48 and completed 600
conversions; the earlier NACK is historical. The owner clarified that the
pressure sensor is not connected, so floating-input voltage variations are not
pressure evidence. Force calibration and sensor response remain pending.

Operator-run Jetson-IO lists i2c2/i2c8/uarta on header 1, without PWM5.
No servo pulse has been sent; root pinmux configuration and reboot are required
before the authorized physical servo test. See [current physical report](physical_connected/report.json).

### Completed physical servo follow-up

The combined SFIO + CLK_M overlay is now loaded. PWM5 uses 19.2 MHz and accepts
50 Hz servo commands. The unloaded FS90 passed two pulse sequences; the owner
confirmed movement on the visible ±100 µs sequence. Final output was explicitly
disabled. ADC communication passed again after the last reboot. The sensor is
not connected, so no pressure response or calibrated force has been tested.
The driver initialization and Jetson-IO/clock fixes pass 13 focused policy,
mock-ROS and real-template/actual-boot-DTB regression checks; the latter modify
only disposable files. Older "no PWM commanded" statements describe the earlier
checkpoint, not this newly authorized physical servo test. No positioning-arm
motor commands were sent. See [physical report](physical_connected/report.json).

### Latest loaded-hold result

The owner requested trial-and-error refinement after cooling. At 1600 µs grip
was insufficient. Brief 1700 µs tests were followed by an explicitly requested
continuous hold; the owner then reported the servo hot again. PWM was disabled
and read back enable=0. Release remains saved at 1200 µs; Grab is unset.
Both 1700 and 1800 µs have failed sustained loaded-hold observation. Latest ADC
status and ten conversions pass; the pressure sensor remains unconnected.
