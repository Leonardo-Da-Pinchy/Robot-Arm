# Pressure monitoring and ordered complete runs

December 8: [tabletop testing and editable drag tilt](drag_tilt.md) adds an
owner-selected provisional 2 kg manufacturer force estimate. The accepted
resting reference is 3.41 V. Approximate readings are distinct from installed
measured calibration. Automatic tabletop correction is now implemented through
the shared combined controller; see [running a tabletop test](tabletop_force_testing.md).

December 7 follow-up: [installed calibration and control](force_calibration_and_control.md)
adds ROS known-load capture, assembly-bound axial-force reporting, optional
force-domain overload supervision and an offline regulator experiment. Physical
calibration remains pending; the combined backend was added December 8.

Implemented December 5, 2026. One **job** is an entire run. The board lists jobs;
selecting one exposes its ordered operations. A stroke is an operation inside a
job, not a separate job by definition. A run can contain several strokes, lifts,
pickups, gripper commands and waits. All nominal motion is previewed together;
execution dispatches operations in order and each stroke remains one continuous
controller action. A combined RViz preview is a visualization, not a flattened
execution schedule that erases gripper operations.

## Use

Build and source:

```bash
colcon build --symlink-install --packages-select pinchy_motion_interfaces pinchy_force_controller pinchy_force pinchy_bringup pinchy_motion pinchy_moveit_config pinchy_jobs
source install/setup.bash
```

Then use the normal `ros2 run pinchy_jobs start_jobs` or
`ros2 run pinchy_motion start_motion`. Both application launch paths now start
one ADC monitor as well as the existing single arm controller and grabber server.
No startup servo pulse or arm motion is added by the ADC. Close any standalone
`tools/force_sensor.py` reader first: the ROS reader uses the **same exclusive
I2C lock**, not a competing reader that reprograms conversions. Failed/missing
ADC acquisition is published as invalid; an air job in monitor-only mode remains
available. Force-dependent operations reject missing/stale/wrong-mode data.
Both startup commands support `--no-force-sensor`; the low-level planning launch
supports `force_sensor:=false` when attaching to an already running monitor. Do not start a second complete application on one arm.

Hardware-free inspection:

```bash
ros2 launch pinchy_jobs mock_jobs.launch.py
# In that mock session's ROS domain only:
ros2 topic pub --once /pinchy_force/mock_voltage std_msgs/msg/Float64 '{data: 2.8}'
```

The mock-voltage subscription does not exist in hardware mode.

## Signal, bands and logging

`pinchy_force` owns ADS1115 A0 acquisition on the discovered J12 pins 3/5 I2C
controller, address 0x48, gain ±4.096 V. It requests 250 SPS conversions and
reports at a nominal **50 fresh samples/s**. I2C and JSONL disk writes run in
separate workers, outside trajectory/controller updates. Read timeouts, bad
samples, rail/short-like values, missed updates and stale samples are explicit.
There is no motor writer in this package. The standalone CLI now imports the
same acquisition implementation rather than maintaining a duplicate driver.

Persistent configuration: **`calibration/pressure.json`**. A packaged reference
also lives in `src/pinchy_force/config/pressure.json`; explicit ROS `profile`
overrides take priority. Restart the monitor after editing its profile.

The December 5 manual test establishes a useful electrical response, not a safe
force in newtons. The starting voltage-domain bands are deliberately labeled
**provisional**:

| Condition | Starting value |
| --- | --- |
| Unloaded reference | 3.43 V |
| Contact entry | Below 3.31 V, filtered/debounced |
| Target signal band | 2.58–2.98 V |
| High-signal-load stop | At/below 2.13 V, raw overload bypasses filtering |
| Contact hysteresis | 0.03 V |
| Filter time constant / contact debounce | 40 ms / 60 ms |
| Maximum sample age | 150 ms |
| Signal validity envelope | 0.01–3.60 V, plus ADC saturation checks |

These are **not measured writing-load tolerances**. The validity envelope permits
observing the owner's reported ~3.42–3.45 V baseline while separately retaining
`above_nominal_excitation` diagnostics. It does not change the standalone force
calibrator's electrical checks or convert this discrepancy into a newton value.
A zero/near-ground reading could be a short as well as heavy load and is invalid.
Near the baseline, no contact and an open sensor cannot be distinguished solely
by this circuit. The installed `calibration/force_sensor.json` now selects an
approximate manufacturer-reference estimate for testing; clearing its file
selection restores `force_n: null`. A measured assembly-bound curve can replace
the reference later. A press test alone is not that measured calibration.

Both windows display filtered voltage, pressure-band state and **closer / further /
hold / stop**. Tool +Z points holder→nib: +Z is closer, −Z is further. Along a tilted
pen this is not exactly a surface-normal correction; tilt remains independent.
The advisory integrator is limited to ±0.5 mm, 0.2 mm/s and 1 mm/s², uses a deadband,
checks deadlines, and refuses to integrate beyond its travel limit. Its output
is explicitly `applied: false`; it is logged for review, **not sent to motors**.

`/pinchy_force/status` includes raw/filtered volts, sequence/session, sample age,
contact, validity, provisional bands, axial correction advice and recording path.
`/pinchy_motion/status.force_sensor` includes fresh/mode-checked sensor data.
Logs are automatically saved under **`~/.ros/pinchy_force/*.jsonl`**, recording
samples with Unix/monotonic timestamps and the latest job/operation, modeled TCP,
TCP speeds and joint positions from shared motion status. Context is timestamped
and may lag up to the motion-status publication interval; this is diagnostic
correlation, not a hard-real-time synchronized force/encoder measurement.
Repeated sample sequences are not logged as new conversions. Queue overflow and
recording errors are exposed; logging never blocks the arm controller.

Each stroke can select **Pressure: monitor only** or **stop on stale/high signal**.
In supervision mode, missing/stale/invalid data or a configured overload aborts the
remaining run and invokes the existing powered hold. A hold does not guarantee
mechanical unloading. No torque-off or unvalidated automatic retreat is added.
Ordinary commissioning/air paths monitor and record without enabling pressure
motion or silently changing drawing speed.

### Automatic tabletop correction

Both windows also offer **Automatic paper contact and pressure**. It selects
`pressure: regulate` in ordered jobs and `pressure_mode: regulate` in point sets.
The combined controller executes one timed stroke, adjusts a checked tabletop
normal offset from direct ADC samples, recovers lost contact, and unloads on
completion. The separate advisory integrator above remains diagnostic.
Preview validates the correction corridor and speed band; the controller checks
sensor freshness, identity, combined joint rates and travel every update.
See [workflow and bounds](tabletop_force_testing.md). Physical loads, mark quality
and mechanical response remain to be established by IRL tests;
`hardware_qualified` remains false.

## Ordered operation files and pickup

Schema 1 motion jobs remain accepted. Schema 2 makes full-run intent explicit.
Supported `kind` values:

- `stroke`: continuous point-set path; one controller action, original timing.
- `pen_up`: continuous transit/lift point set with ordinary endpoint ramps.
- `pickup`: bounded holder-aligned approach, opening, insertion, grip and extraction.
- `grab`, `release`: commands to the **existing** PWM server; wait for completion.
- `wait`: an explicit bounded pause, up to 10 seconds.

Example structure (motion point-set objects are omitted here for readability):

```json
{
  "schema_version": 2,
  "job_id": "drawing-with-pen-1",
  "name": "One complete drawing run",
  "steps": [
    {"step_id": "pickup-1", "kind": "pickup", "pickup": {
      "holder": "pen_hole_1", "clearance_m": 0.06,
      "use_staging": true, "clearance_height_m": 0.28,
      "insertion_m": 0.06, "speed_m_s": 0.002,
      "stop_on_contact": true, "require_contact": false
    }},
    {"step_id": "settle", "kind": "wait", "duration_s": 0.2}
  ]
}
```

Append your stroke and retract point sets after the pickup. A packaged example
`04_ordered_air_run.json` demonstrates gripper/stroke/lift/wait ordering on mock;
`05_nominal_rack_pickup.json` records the nominal rack request, **not a feasibility
or physical-clearance certificate**. The UI adds pickup/grab/release/wait operations
and displays their parameters. JSON can specify pickup bounds and contact policy.
Global drawing speed bands do not override the slower pickup insertion speed.

Pickup uses the selected `pen_hole_N_tip` **seated nib** TF and its downward axis.
The nominal active-tip line runs from that datum plus 60 mm clearance down at
most 60 mm; the tool's real bare mouth is offset behind the nominal tip. This
keeps source-frame meaning explicit rather than confusing rack mouth and nib.
With the V2 standard Sharpie the nominal mouth is ~79.55 mm behind the tip, giving
roughly 15 mm mouth clearance over the modeled stored pen at the default top pose.
Actual installed pen height/holder clearance must be verified.

The sequence is: collision-checked approach → Release → one straight descent →
confirmed stop at sensor contact or depth → Grip (1800 µs/one second/off) → one
straight extraction to the same original height. No broad collision exclusions
are added. The current pen collision envelope is conservatively retained for an
empty tool; physical pickup cannot be qualified until empty/loaded states and
stored-pen/holder contacts are checked.

Sensor-stop mode requires an initially unloaded, fresh sensor. `require_contact`
can reject reaching depth without contact; when false, reaching the bounded depth
is allowed as explicitly requested. Missing/stale/invalid sensing or overload
fails, never silently substitutes the depth fallback. With `stop_on_contact:false`,
only the bounded geometric insertion is used. Exact time reversal of the selected
insertion preserves the extraction branch. On early contact, shared powered hold
is acknowledged; the actual stopped point must lie on the verified insertion
line. Its return is validated **before Grip**. A failed branch sends no grip and
no remaining operations. External Stop is never cleared by the contact handler.

Physical pickup is gated by **`calibration/pickup.json`**: measured installed
geometry/empty and loaded collision states, stopping distance, qualified voltage
thresholds when used, matching calibrated-model hash, maximum travel and speed.
These are unqualified defaults, not a checkbox a downloaded job can authorize.
The gateway verifies qualification again before execution. The [pickup setup](pickup_setup.md)
adds bounded repeated seating and optional supported post-grip checks. Unqualified
physical pickup can be planned for display, but no executable token is retained.
Rack reachability can
still fail; sensor integration does not fix IK/clearance or establish coverage.
[Attended hover-drop return and marker state](pickup_setup.md) now use separate
plan/execute steps and visual confirmations. Unattended tool changes and website
queue integration still need qualification; no gravity landing/identity proof is claimed.

All nominal operations are checked before issuing a single-use execution token;
failed later planning retains no executable prefix. Execution keeps the shared
operation lock for the entire run, checks scene and start between operations,
waits for the PWM server's timed-off completion, and discards the remaining run
on Stop/error. Old previews cannot replay a grip. Recovery requires replanning.
Complete jobs retain 64 steps and 512 input waypoints. The aggregate preview/validation
record allows 12000 samples / 300 seconds so insertion, repeated probes and
extraction fit together. Each dispatched motion still has its original
3000-sample / 120-second cap; every interval remains checked. The aggregate
record is never dispatched as one controller goal. Planning budgets remain.

## HTTPS job board contract

**Fetch HTTPS jobs** imports complete runs into the selector without executing,
claiming or acknowledging them. Provisional read-only contract:

```json
{"jobs": [
  {"job_id": "drawing-1", "name": "Drawing 1", "url": "/jobs/drawing-1.json"}
]}
```

Inline normalized manifests are also accepted. Every descriptor's ID must match
its downloaded manifest. Downloads and redirects stay on the endpoint's HTTPS
origin; TLS is verified, requests time out, sizes/counts are bounded, and remote
`point_file` paths, executable tokens and duplicate IDs are rejected. Bearer auth
can be supplied in **`PINCHY_JOB_TOKEN`**; the default index URL can be supplied in
**`PINCHY_JOB_ENDPOINT`**. Credentials are not saved in job files. Jobs have separate
selection/status; importing/selecting/editing never dispatches a controller goal.
Tokens are tied to the current preview, not saved in the catalog.

The team's real URL, payload/auth contract and claim/status/retry lifecycle have
not been supplied. This adapter is tested against the stated provisional contract;
connection to the real HTTPS service, SVG/surface conversion, claim/ack and remote
status reporting remain external integration work. It is not claimed complete.

[Tests and connected-ADC evidence](validation/force_jobs_2026_12_05/validation.md).
