# Force calibration and normal-control reference validation

December 7, 2026. All acquisition used mock data; no physical motors, PWM or
I2C transactions were commanded. Default calibration selection remains empty,
force thresholds null and physical contact unqualified.

## Software and ROS checks

`pinchy_force` builds with `colcon build --symlink-install --packages-select
pinchy_force`.

The [focused pytest run](focused_tests.log) passed **79 tests** across:

- `test_force_calibration_runtime`, `test_force_regulation`, `test_pressure_policy`,
  `test_force_sensor`, `test_force_monitor`;
- `test_job_operations`, `test_pickup_execution`, `test_job_panel`, `test_pose_panel`.

Checks cover measured interpolation/no extrapolation; circuit/assembly/source
binding; raw overload bypass; unavailable/stale/nonfinite force; unique-sample,
stable, stationary capture; backups; source age and retained messages; outage
debounce reset; calibrated ROS publication/logging; and a real capture CLI process
subscribing to one mock monitor. Two old pickup fixtures were brought up to the
current response fields and isolated from the owner's active rack calibration.
Supervised execution rejects session/profile/calibration changes before another
operation is sent.

The full isolated mock stack passed all **four** selected tests in
`python3 -m unittest -v test_ordered_job_system`: ordered continuous motion and
grip/wait, cancellation before later grip, overload abort before release, and
sensor-process loss causing hold/discard. Runtime was 58.452 s. Saved ROS
[launch log](ordered_mock_launch.log) and [mock grabber log](ordered_mock_grabber.log)
retain operation/stop diagnostics; original temporary artifacts were under
`/tmp/pinchy-cartesian-tests-dp5v8wwo`.

## Synthetic pressure experiment

Reproduce from `robot_software/`:

```bash
python3 tools/force_control_study.py \
  --output /tmp/force-reference.json --plot /tmp/force-reference.png
```

[Trace](simulation.json), [plot](simulation.png). A synthetic 1000 N/m compliant
surface with 40 ms delayed sensing and 6 mm/s nominal tangential progress produces
approximately 0.363–0.634 N, with peak outward/inward correction magnitude
0.0699 mm inside a ±0.5 mm reference bound. Integrated error outside the synthetic
0.45–0.55 N band is approximately 24% lower than fixed height. Tangential progress
is unchanged in this Cartesian model. Tests also inject sensor failure, raw
overload, contact loss, deadline failure, Stop and exhausted travel.

This is not full robot/PTY force regulation or proof of physical stability.
There is no joint trajectory, collision corridor, measured spring model or
production motor-controller integration in the experiment. Physical known-load
calibration, supply discrepancy, spring travel, load path, stopping latency and
production regulation remain open under 13c/13/23.
