# Force acquisition and ordered jobs validation — December 5, 2026

[Implementation, configuration and remaining work](../../force_runtime_and_ordered_jobs.md).

| Suite | Passed | Time |
| --- | --- | --- |
| [force-cli-test](force-cli-test.log) | 5 | 0.00 s |
| [pressure-policy](pressure-policy.log) | 10 | 0.01 s |
| [force-monitor-test](force-monitor-test.log) | 3 | 3.92 s |
| [job-files-test](job-files-test.log) | 6 | 0.07 s |
| [job-operations](job-operations.log) | 10 | 0.03 s |
| [pickup-execution](pickup-execution.log) | 9 | 0.12 s |
| [job-panel-test](job-panel-test.log) | 9 | 0.92 s |
| [force-startup](force-startup.log) | 9 | 0.25 s |
| [force-grabber-system](force-grabber-system.log) | 5 | 15.81 s |
| [job-launch](job-launch.log) | 1 | 36.42 s |
| [jobs-ordered-test](jobs-ordered-test.log) | 4 | 154.81 s |
| [ordered-operations-system](ordered-operations-system.log) | 4 | 44.70 s |

**75 checks passed.** [Machine-readable summary](report.json).

Tests cover voltage filtering/debounce/hysteresis, bad/short/saturated/nonfinite
input, sensor age and sequence replay, bounded axial advice/deadlines, live mock
acquisition/log correlation, schema/HTTPS constraints, nominal rack-axis geometry,
pickup branch validation before grip, exact reverse motion, Stop/scene changes,
model-bound physical qualification, Qt editing/selection and shared startup.
The full mock ROS tests execute continuous strokes interleaved with gripper and
wait operations, verify no replay, cancel/hold, stop on overload and actual sensor
process loss, and confirm no later gripper action after failure.

[Normal complete-job execution report](job_execution_report.json),
[job window](job_window.png), [product launch report](product_launch_report.json),
[ordered-operation launch log](ordered_system_launch.log).

## Connected ADC check

The installed ROS reader was additionally tested against the real ADS1115 in an
isolated sensor-only ROS domain. **101 fresh valid voltage samples** were saved
over approximately two seconds, ranging 3.395–3.421 V. No I2C/recording error.
No deliberate pen loading was requested in this short check; the earlier manual
press/release response remains the pressure-response evidence.
[ADC report](physical_adc/report.json) and raw recording in that directory.
No physical arm or PWM/GPIO output command was sent; no running hardware stack
was restarted. ADC acquisition/configuration is the only physical peripheral
access in this validation.

## Limits and unclosed requirements

- This is **not** physical pickup execution, rack coverage or measured retention
  qualification. Nominal rack pickup can still be rejected for IK/collisions.
  Its early-stop/grip/extraction state logic has mock tests; installed geometry,
  empty/loaded collision and stopping distance remain unqualified.
- Voltage bands are provisional, not calibrated Newtons or independently safe
  writing loads. The above-nominal excitation discrepancy remains diagnostic.
- Axial recommendations are explicitly unapplied. Continuous drawing-force motor
  correction is **not implemented/enabled**; it needs the combined bounded
  controller/collision/timing integration described in the guide.
- HTTPS import tests use a mocked read-only index/download contract; there was
  no real endpoint/authentication, job claim, acknowledgement or remote write.
- Real force-node access used the same exclusive ADC lock as the standalone CLI.
  Its read session ended and released the bus. Existing arm/grabber settings and
  all joint/model safety behavior are retained.

Saved pressure, pickup and grabber profile snapshots are included for reproducing
these results. The current workspace profiles remain the operational source.

