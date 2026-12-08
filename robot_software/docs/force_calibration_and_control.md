# Installed force calibration and control

Step 13c includes known-load capture, assembly-bound calibration, axial-force
estimates, overload supervision and a combined motion/pressure controller for
automatic tabletop tests. The saved circle now acquires contact, adjusts pressure,
recovers lost contact and unloads automatically. See the
[operator workflow](tabletop_force_testing.md). Installed-load measurements and
physical drawing acceptance remain for the owner's IRL tests.

December 8 testing mode: the owner requested approximate calibration rather than
waiting for known loads. The active configuration now selects the provisional
**DF9-16@2kg manufacturer reference** using 3.41 V and 10 kΩ. Both windows show
approximate N, with `force_estimated: true`, `force_calibrated: false` and explicit
reference provenance. A separate sensor-only hardware check passed 401/401 samples;
no robot motion was issued. [Circle/tilt test workflow](drag_tilt.md).

## Capture known loads

Build `pinchy_force` and source the workspace normally. The running monitor
continues to own I2C; `force_calibrate` only subscribes to `/pinchy_force/status`.
Use the same ROS domain. Keep the arm stationary and apply independently known
axial loads to the installed pen/holder. Do not run the standalone I2C reader
alongside the monitor.

December 8 owner clarification: **3.41 V is the accepted resting reference from
the Jetson pin in use**, not an unresolved supply blocker. The installed runtime
configuration uses 3.41 V as its working divider reference. This is a software
reference setting, not a change to electrical power or GPIO. Capture validates
against the supplied reference and ADC range rather than a hardcoded 3.3 V ceiling.
The owner believes the sensor is the **DF9-16@2kg**; retain that variant as
provisional until the purchase identification is confirmed. Its manufacturer
curve can support approximate estimates, independently of installed-load calibration.

From `robot_software/`, with shell variables set to measured values:

```bash
ros2 run pinchy_force force_calibrate capture --hardware \
  --calibration calibration/df9_16_loading.json \
  --assembly-id 'installed-sensor-pen-holder-preload-v1' \
  --excitation "$EXCITATION_V" --resistor "$RESISTOR_OHM" \
  --force-newtons 0 --samples 64
```

Repeat for several independently known loads in increasing order. A mass gives
`mass_grams × 0.00980665` N only when its weight passes through the axial sensor
load path. Include zero and the intended overload range. Two distinct loads are
the software minimum; use more to characterize the nonlinear installed sensor.

Capture requires distinct fresh conversions from one session/profile, rejects
reported active motion, and checks stability: default standard deviation ≤20 mV
and peak-to-peak ≤100 mV. These are rejection thresholds, not measured accuracy;
tighter limits are selectable. Invalid/stale/saturated readings, session changes
and timeout save nothing. Updates use a file lock, atomic replacement and backup.
Mock/physical measurements and loading/unloading curves cannot be mixed.

Capture unloading measurements into a separate file with `--direction unloading`:

```bash
ros2 run pinchy_force force_calibrate review \
  --calibration calibration/df9_16_loading.json \
  --compare calibration/df9_16_unloading.json
```

Comparison reports each independent known load's error against the loading curve
and marks out-of-range voltages. Also measure hysteresis, hold drift, orientation,
side-load sensitivity, usable spring travel and stopping latency. A reviewed
curve does not qualify hardware.

## Select a reviewed calibration

Edit `calibration/force_sensor.json`: set `calibration_file`, matching
`assembly_id`, measured `excitation_v` and `resistor_ohm`. Relative calibration
paths resolve beside this configuration. Packaged defaults are in
`src/pinchy_force/config/force_sensor.json`. Empty `calibration_file` restores
voltage-only monitoring; the installed file currently selects the manufacturer
reference. `force_limits_n` remains null. Restart the existing monitor
through normal application startup after editing. A direct monitor accepts the
ROS parameter `calibration_config`; do not start a second ADC owner.

The monitor validates format, circuit, assembly and mock/physical provenance
before opening I2C. `calibration_id` is the loaded file's SHA-256; no silent
reload occurs during execution. Sensor, pen, holder, preload or circuit changes
require a new assembly ID and curve. The software validates the declared ID;
physical installation identity still requires operator verification.

`force_n` is the filtered **axial-load estimate**; `raw_force_n` bypasses filtering
for overload evaluation. Neither is a measured normal-force vector. Invalid
electrical samples, stale data and raw/filtered voltages outside the curve never
become extrapolated force. `force_calibrated` describes the current estimate;
`hardware_qualified` stays independent and false for this setup.

After measuring actual operating loads, optional `force_limits_n` contains
`contact`, `target_min`, `target_max` and `overload`, strictly increasing in N.
The curve must cover zero through overload. No thresholds are guessed or enabled
by this change. Unavailable force becomes invalid when these limits are selected;
raw or filtered overload sets the existing overload state. The job window's
**stop on stale/high signal** mode holds through the shared gateway and discards
remaining operations. Monitor-only remains monitor-only. Calibrated band/advice
are reported separately; pickup contact debounce retains its voltage threshold.

Consumer freshness uses original acquisition time plus conservative source age
and residence time on the same Jetson monotonic clock. Retained DDS data cannot
appear fresh on receipt. Contact debounce restarts after an acquisition outage.
Supervised previews bind session, pressure profile and calibration identity;
replacement requires replanning.

## Offline normal-force reference

```bash
python3 tools/force_control_study.py \
  --output /tmp/force-reference.json --plot /tmp/force-reference.png
```

`pinchy_force.regulation.NormalReference` has a deadband force-to-normal-velocity
law with displacement, velocity, acceleration and braking-reserve bounds.
Positive offset is **outward along the surface normal**, unlike positive tool-Z
pickup advice. Sensor/deadline/session/calibration failure, raw overload, contact
loss and corridor exhaustion latch faults. It rejects hardware samples, has no
motor/action client and cannot enable physical contact.

The [saved plot](validation/force_calibration_2026_12_07/simulation.png) and
[numeric trace](validation/force_calibration_2026_12_07/simulation.json) use a
synthetic 1000 N/m spring, 40 ms sensing delay and 6 mm/s tangential reference.
The experiment reduces force-band error versus fixed height while retaining
that reference. It does not remain perfectly in band or validate real IK,
collisions, joint rates or robot stability. Its gains/loads are not deployment
settings.

The offline experiment above is retained as a separate study. The actual
`pinchy_force_controller` backend now owns combined trajectory/pressure output,
using a collision-checked IK correction corridor, direct fresh sensor samples,
and combined joint-rate limits. `pressure: regulate` is supported for checked
horizontal tabletop strokes with an explicit approach. It uses provisional
voltage bands while displaying the selected approximate force estimate.
See [automatic tabletop testing](tabletop_force_testing.md) for bounds, phases,
fault behavior and the remaining physical measurements.

See [runtime integration](force_runtime_and_ordered_jobs.md),
[force/tilt design](drawing_force_and_pen_tilt.md), and
[validation](validation/force_calibration_2026_12_07/validation.md).
