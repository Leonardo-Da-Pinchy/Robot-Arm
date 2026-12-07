# Pressure monitoring and ordered complete runs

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
colcon build --symlink-install --packages-select pinchy_force pinchy_motion pinchy_moveit_config pinchy_jobs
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
by this circuit. Readings remain `force_n: null` until a measured calibration is
actually integrated; a successful press test is not that calibration.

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

### What automatic drawing correction still requires

Continuous motor correction is **not enabled or claimed implemented**. The stock
position JointTrajectoryController owns the approved timed path. Replacing it
with short goals for every ADC sample would preempt the current action and risk
waypoint stops, unpreviewed geometry and speed-band violations. Its documented
[single-goal/preemption contract](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html#preemption-policy)
is why monitoring/advice is separate from a motor controller.

The next layer must use one combined trajectory/force-reference controller,
prevalidate a bounded correction corridor on the selected continuous IK branch,
reserve joint speed/acceleration, and preserve tangential speed, collision/limit,
Stop/free-drive and no-replay contracts. It also needs installed-load calibration,
usable spring travel and measured latency/stability. `pressure: "regulate"` is
explicitly rejected rather than silently pretending to regulate. See the
[detailed force/tilt design](drawing_force_and_pen_tilt.md). `hardware_qualified`
remains false. The ADC is not a safety-rated force limiter.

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
The gateway verifies qualification again before execution. Rack reachability can
still fail; sensor integration does not fix IK/clearance or establish coverage.
Automatic pen return/storage and robust multi-pen inventory are still needed for
unattended tool changes; explicit lift/transit/release operations remain available.

All nominal operations are checked before issuing a single-use execution token;
failed later planning retains no executable prefix. Execution keeps the shared
operation lock for the entire run, checks scene and start between operations,
waits for the PWM server's timed-off completion, and discards the remaining run
on Stop/error. Old previews cannot replay a grip. Recovery requires replanning.
The existing initial limits remain: 64 steps (16 until 2026-12-06), 512 input waypoints, 3000 trajectory
samples / 120 seconds, and the existing planning budgets.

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
