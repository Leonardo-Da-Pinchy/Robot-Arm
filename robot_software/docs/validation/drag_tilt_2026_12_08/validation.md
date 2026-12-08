# Drag tilt and provisional sensor estimates

The owner's requested editable **Drag tilt** angle defaults to **0°**. UI tests
cover edit/invalidation, selected-stroke persistence, old-file zero default,
loading a circle and clearing tilt on a lift. Geometry tests cover unchanged XYZ,
constant lean angle, reverse travel, periodic heading at a closed seam,
nonuniform sampling, projected normals and rejection of cusps/corners/bad modes.

The focused file/UI/geometry/pipeline run passed **93 tests** across
`test_pose_panel`, `test_job_panel`, `test_pen_tilt`,
`test_force_calibration_runtime`, `test_job_files`, `test_job_operations` and
`test_drawing_pipeline`. The four changed packages build, including the extended
`PlanPath` interface. The final expanded run also included `test_force_sensor`
and `test_nominal_paths` and passed **110 tests**. A full mock stack additionally passed both selected
`test_pen_tilt_system` cases in 43.207 s: a 3° tilted air stroke planned/executed
on the existing controller, and invalid tilt modes/approach requests rejected.
The [tilt report](tilt_report.json) retains duration and modeled speed checks.

The unchanged 100 mm tabletop circle passed a full preview with the current
saved arm calibration and **0° tilt**. Duration 26.3399 s, planning time 70.3445 s,
modeled cruise 4.079–17.920 mm/s and minimum pen-pitch reserve 1.85°.
[Circle report](tabletop_circle_preview.json). There was **no physical arm
execution**; the saved example is still an air trace at its original height.

## Physical sensor-only check

The one hardware ADC owner was run alone for eight seconds on isolated ROS
domain 230, with no motion/PWM client. All **401/401** published samples were
valid. Latest voltage was **3.418375 V**, approximate force **0 N at rest**.
`force_estimated` was true, `force_calibrated` false, source
`manufacturer_reference`. [Summary](sensor_check.json),
[recording](physical_sensor/20261208T111946-34eb8dde.jsonl).

The active curve is `calibration/df9_16_2kg_reference.json`, visually sampled
from the manufacturer's REV2.1 2 kg graph (page 3). Provenance, approximate
resistance samples, 3.41 V/10 kΩ conversion, zero anchor and reference-only
50 mV resting tolerance are recorded in that file. Below the first ~60 g graph
point, the curve is estimated between that point and zero. Readings are display/
logging estimates, not installed calibration. Automatic force correction remains
off; no physical contact qualification was changed.
