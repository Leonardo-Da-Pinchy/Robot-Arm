# December 4 V2 hand integration validation — December 5, 2026

Correct source: December 4 V2 archive, Plate 38 and Key 1. See
[implementation and registration](../../hand_v2_integration.md).
No physical arm, grabber, PWM or GPIO command was issued.

## Results

| Check | Result |
| --- | --- |
| V2 provenance, deterministic regeneration, mount registration, source-nib TCP at 107 poses, selected-key envelope, guarded table migration | 6 tests passed ([log](model.log)) |
| CAD positioning chain, limits, FK and tool frames | 7 tests passed ([log](arm.log)) |
| Retained December 2 base/rack/camera import and migration contracts | 5 tests passed ([log](base.log)) |
| Full ROS mock job preview/execution, Qt panel, cancellation/stale-scene/replay behavior | 4 tests passed in 102.5 s ([log](jobs.log), [execution report](job_execution_report.json), [window](job_window.png)) |
| Real hardware-driver logic against isolated PTY servo emulator; both wrap directions, ±199.951° wrist positions and relock at both bounds | 1 test passed in 15.6 s ([log](wrist.log), [report](wide_wrist_report.json)) |
| Plane fit, mock teaching/activation and reload | 8 tests passed in 24.3 s ([log](table.log)) |
| URDF syntax/tree | check_urdf passed ([log](urdf.log)) |
| Installed model assets | All mesh references resolve; new CAD registration installed |

Total: **31 tests passed**. Mock suites used separate ROS domains (219 and 216);
the wrist emulator used an isolated temporary table profile. These are software
integration checks, not physical drawing accuracy or full job coverage tests.
Tests importing ROS packages require sourcing `/opt/ros/jazzy/setup.bash` and
`install/setup.bash` first.

## Model and calibration evidence

- Mount interface: 1,271 vertices each, maximum symmetric CAD residual
  0.0000039 mm. Positioning joint origins/axes/order, other geometry and inertias
  match [the pre-update model](model_before.urdf).
- Bounded wrist_roll remains −200°…+200°; other limits remain unchanged.
- Source-derived standard Sharpie TCP in holder coordinates:
  (−0.070205962, −166.548362732, 18.779862181) mm; axial reach increased
  15.548 mm from the former 151 mm model. Physical seating remains unverified.
- Bare teaching face stays (0,−87,18.8) mm. [Migration audit](table_migration.json)
  confirms all ten measurements, fit, datum and activation preserved. Table
  Z remains −5.543838099537364 mm. [Original profile](table_before.json) retained;
  calibration-directory backup also retained.
- Source manifests and rebuilds are deterministic; all selected meshes retain
  source millimetre units with URDF scale 0.001.

## Practical limits

The key collision shape contains its full rotary sweep because its live CAD angle
is not measured. This can reject extra paths. The hand body is a source rest-pose
snapshot; spring compression and physical masses/inertias are unqualified.
The Mini frame is historical and unqualified for this hand. Previous saved poses
keep their world coordinates; previous coverage results must not be treated as
qualification of this longer Sharpie TCP. Load the model on the next normal
controlled startup and regenerate previews before execution.
