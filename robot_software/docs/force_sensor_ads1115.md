# Standalone ADS1115 + DF9-16 force-sensor tool

December 8 owner clarification: the approximately **3.41 V resting signal is
accepted** for the Jetson pin used. Historical supply-discrepancy notes below
are superseded; this is not a blocker for sensor testing. The installed working
reference in `calibration/force_sensor.json` is 3.41 V. The owner believes the
sensor is the **2 kg variant**, pending purchase confirmation. Reference curves
exist in the manufacturer's DF9-16 REV2.1 datasheet (pages 2–3); earlier wording
about no usable curve refers to installed calibration, not absence of reference
curves. See [current calibration workflow](force_calibration_and_control.md).

> December 5 implementation update: see [force monitoring and ordered complete
> runs](force_runtime_and_ordered_jobs.md). This adds the ROS ADC monitor,
> logging/supervision and ordered pickup/gripper operations. Earlier statements
> below describe the prior implementation; automatic drawing-force motion and
> physical pickup qualification remain pending.

`tools/force_sensor.py` reads the ADC, reports electrical values and optionally
uses measured force calibration. It is standalone: no ROS integration,
grabber-force loop or automatic arm movement. Default operation is mock;
physical I2C requires `--hardware`.

## Datasheets and circuit

The owner identified the sensor as **DF9-16** and supplied its
[datasheet](https://www.sensor-test.de/assets/Fairs/2025/ProductNews/PDFs/DF9-16.pdf).
It describes a two-terminal resistive thin-film sensor, ≤0.3 mm thick, initial
resistance >10 MΩ and typical 3.3 V testing. Force-range variants include 500 g,
2 kg, 5 kg, 10 kg and 20 kg; the installed variant still needs confirmation.
The sensing disk is approximately 10 mm outside diameter, active area 7.8 mm,
overall length 23.2 mm and pin spacing 2.54 mm. The sheet supplies no usable
force/resistance calibration curve. Do not substitute an RP-C or Interlink curve.

The [TI ADS1115 specification](https://www.ti.com/lit/ds/symlink/ads1115.pdf)
provides four single-ended channels (or two differential pairs), signed 16-bit
conversion, programmable gain and 8–860 samples/s over I2C. This tool defaults
to A0-to-GND, ±4.096 V scale and 128 SPS, using single-shot conversions and
explicit completion polling. The selected gain does not permit input above VDD.

Use the DF9-16 datasheet's **pull-up resistor** circuit:

```text
3.3 V ---- fixed resistor (start with 10 kΩ) ----+---- ADS1115 A0
                                               |
                                            DF9-16
                                               |
                                              GND
```

Force increases sensor conductance, so **voltage falls as force rises**.
`R_sensor = R_fixed × V_A0 / (V_excitation − V_A0)`.
The 10 kΩ value is a starting circuit choice, not a manufacturer calibration;
choose it against the actual force range and noise, then calibrate that circuit.

| ADS1115 breakout | Jetson J12 |
| --- | --- |
| VDD | Physical pin 1, 3.3 V |
| GND | Physical pin 6, common ground |
| SDA | Physical pin 3 |
| SCL | Physical pin 5 |
| ADDR | GND for address 0x48 |
| A0 | Divider junction above |
| ALERT/RDY | Unconnected for the polling tool |

Keep breakout pull-ups at 3.3 V, never 5 V on the Jetson I2C pins. Other analog
inputs must also remain within the ADC supply rails. The current host maps pins
3/5 to `c250000.i2c`, **/dev/i2c-7**; the tool discovers that controller rather
than assuming bus numbering on every system. `--bus` is available for a verified
alternative. It targets only the selected address and never scans other buses.

## Run

The current Jetson already has Python 3.12 and smbus2 0.6.1. A separate peripheral
environment can use `tools/requirements-peripherals.txt` on other systems.

```bash
cd /home/leo/Robot-Arm/robot_software
/usr/bin/python3 tools/force_sensor.py read --count 5
/usr/bin/python3 tools/force_sensor.py status --hardware
/usr/bin/python3 tools/force_sensor.py read --hardware --count 0 --hz 20
```

`force_sensor` is also a shortcut after sourcing `connect.sh`. Ctrl+C stops
streaming and closes I2C. Output contains raw signed counts, volts, estimated
resistance, quality flags and `force_n: null` until calibrated. Missing hardware,
conversion timeout and electrical-range errors are not reported as zero force.
Near the supply rail, an unloaded sensor and disconnected sensor cannot be
distinguished by this two-wire circuit alone; near ground may mean high force
or a short. These cases are flagged.

The one targeted status read during development returned I2C error 121: no
successful response at 0x48. Bus/device access was available. Physical wiring,
power/address and actual sensor response remain to be verified; no ADC/force
hardware qualification is claimed.

## Connected-ADC follow-up — November 24

After connecting the ADC, bus 7/address 0x48 returned configuration 0x8583 and
completed 600 A0 conversions at a 10 Hz reporting rate. This supersedes the
earlier NACK as the current communication result. The owner subsequently
clarified that the force sensor is **not connected**. The approximately
0.914–3.454 V variations are not pressure evidence; unconnected analog inputs
can float. No sensor response, resistance or physical force is qualified.
High readings exceed the nominal 3.3 V excitation and are correctly flagged.
Connect the complete divider and check excitation before load calibration.
See [physical recording/report](validation/peripherals_jobs_2026_11_24/physical_connected/report.json).

## Connected sensor follow-up — December 3

The owner connected the DF9-16/10 kΩ divider to A0. A 300-sample physical
recording over 29.96 seconds captured repeated manual presses: unloaded
readings were approximately 3.41 V; pressed intervals fell to roughly
2.0–2.4 V and recovered on release, with a later press reaching 1.336 V.
This confirms an electrical pressure response, superseding the November 24
unconnected-sensor result. Applied force was not measured, so no newton
calibration or robot pressure-control capability is claimed.

The unloaded reading exceeds the configured 3.3 V excitation. The tool correctly
flags that discrepancy rather than reporting a resistance or force from it.
Measure the actual divider supply/A0 with a meter and resolve the supply-versus-
ADC reading before force calibration. No supply value, calibration or electrical
validation threshold was changed to hide the discrepancy.
See [recording and validation](validation/camera_adc_2026_12_03/validation.md).

## Calibrate the assembled force path

Mount the sensor with the same pad/contact area, preload and backing it will use
in the holder. Apply several known forces consistently in one loading direction;
sensor hysteresis and creep mean another assembly may give different results.
For a known mass, force in newtons is `mass_grams × 0.00980665`.

```bash
# Unloaded/preloaded baseline, if that represents zero applied drawing force:
force_sensor capture --hardware --force-newtons 0 \
  --samples 64 --calibration calibration/df9_16.json
# Repeat capture with each measured known force, e.g. 100 g = 0.980665 N:
force_sensor capture --hardware --force-newtons 0.980665 \
  --samples 64 --calibration calibration/df9_16.json
force_sensor read --hardware --count 0 --hz 20 \
  --calibration calibration/df9_16.json
```

At least two monotonic points are required; use more for the sensor's nonlinear
response. The tool interpolates within the measured voltage range and never
extrapolates force. Divider settings must match, and mock calibration cannot be
used for physical force reporting or mixed into a physical capture file.
This produces a calibrated estimate, not an independently certified force reading.


## Optional future pen-seating stop

Roadmap **13c** now includes optional integration with the
[pen pickup sequence](pen_pickup_plan.md): during the final straight-down
insertion, detect the pen contacting the sensor at the back of the holder, stop
and hold the arm, then permit gripping. Deferred; disabled by default. The current
standalone ADC reader does not stop the robot or implement this sequence.

Before enabling, verify the assembled sensor response and calibrate a contact
threshold/noise rejection; measure total sample/communication/controller stopping
latency and corresponding insertion distance. Enforce independent insertion
travel/speed bounds. Invalid/stale readings or reaching the depth limit without
contact must stop/hold and report failure in this mode. Integrate through the
shared motion gateway, without a second servo writer. Drawing-force regulation
is a separate capability.

## Drawing-pressure integration design — December 3

The owner now intends to use the sensor for writing pressure. See the
[detailed pressure/tilt design](drawing_force_and_pen_tilt.md) for mechanical
load-path requirements, ROS acquisition, bounded normal correction through the
shared controller, real-time limits and interactions with a tilted pen. This
is analysis only; the standalone script and production execution remain
unchanged. Pressure sensing/control is tracked in roadmap 13c; the separate
rear-contact pickup stop remains optional.

## Installed pen response — December 5

With the sensor installed, the owner manually pressed/released the pen during a
600-sample/30-second A0 recording. Voltage dropped from about 3.42 V to 1.992 V
and returned to about 3.42–3.45 V, demonstrating a clear electrical response.
Timing was not synchronized precisely; no force value was measured. The earlier
above-3.3 V discrepancy persists and must be checked before force calibration.
No pressure-control or motor action was enabled.
[Recording and limits](validation/pen_force_2026_12_05/validation.md).
