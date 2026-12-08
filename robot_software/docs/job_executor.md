# Local job executor and separate control window

> December 5 implementation update: see [force monitoring and ordered complete
> runs](force_runtime_and_ordered_jobs.md). This adds the ROS ADC monitor,
> logging/supervision and ordered pickup/gripper operations. Earlier statements
> below describe the prior implementation; automatic drawing-force motion and
> physical pickup qualification remain pending.

Both application windows offer explicit **Start free drive / End free drive**
for supported-arm manual positioning and relocking at actual feedback. See the
[free-drive workflow and limitations](free_drive.md). Open **Table plane…** only when needed; see
[table teaching](table_plane_calibration.md).

`pinchy_jobs` is the local final-product UI foundation. It loads explicit point-set
jobs, edits/reorders steps and poses, controls drawing speed bands and previews
the **complete operation** before one Execute. It uses the existing MotionServer,
MoveIt model/scene, RViz layout, trajectory controller and motor driver. It adds
neither another arm writer nor a second RViz configuration.

## Start

Build/source the workspace as usual. For a separate mock session, including the
existing RViz view, job window and mock-only grabber:

```bash
ros2 launch pinchy_jobs mock_jobs.launch.py
```

For a complete physical session, use the shared guided startup:

```bash
ros2 run pinchy_jobs start_jobs
```

This uses the same ±120° capture, zero/hold and controller handoff as
`ros2 run pinchy_motion start_motion`. After handoff it starts one planner/motion
server, one grabber server using `calibration/grabber.json`, the shared RViz view
and the job window, on the same ROS domain. Grabber startup sends **no pulse**;
physical commands require fresh shared arm readiness. Grab closes at 1800 µs for
one second, then PWM off without opening; Release is 1200 µs.
`--no-gui` keeps the backend servers running. `--no-grabber` is an explicit
arm-only/reuse option; `--grabber-calibration PATH` overrides the saved profile.
Missing/invalid grabber configuration or unconfigured pinmux/servo clock is
reported before motor startup. An existing grabber on that ROS domain is rejected
before startup unless the operator explicitly opts out of creating another one.

Choose **start_jobs or start_motion** at normal startup; both own the same arm
startup lifecycle. When a normal session is already running, attach only the job
window on its ROS domain instead:

```bash
ros2 launch pinchy_jobs job_ui.launch.py hardware:=true
```

`job_ui.launch.py` intentionally starts only the window. `jobs.launch.py` is the
full application layer for an already controlled arm; `start_jobs` selects it
after the safe handoff. `mock_jobs.launch.py` adds mock control to that same job
application layer, so the final and testing launch paths share planner/grabber
configuration. Existing Cartesian controls may remain open; the shared gateway
accepts one planning/execution operation at a time.

Both startup paths and complete mock job execution are covered by the
[shared startup validation](validation/shared_application_startup_2026_11_24/validation.md).

## Window workflow

1. Load a job or add saved point-set steps. The first example contains two small
   air strokes with separate retracts. The second contains the owner's measured
   cylinder air circle as one stroke; see [dimensions and placement](measured_cylinder_test.md).
   The former tabletop square and lifts have been removed from selectable examples.
2. Review each step's XYZ/RPY/contact table, step order and stroke/pen-up kind.
   Append current pose captures encoder/model feedback only. Joint position bounds
   are displayed read-only; physical range review still uses calibration tools.
3. Set joint speed/acceleration caps and TCP min/max/acceleration. These settings
   apply across the job; a positive drawing-speed floor applies to stroke steps,
   while pen-up/lift steps retain ordinary start/end ramps. Existing normals and
   geometry are not silently relaxed. Normal-cone selection is not implemented.
4. Plan complete job. The window reports the current step and existing planning
   stage/count/ETA. Nothing moves. Review the full RViz preview and duration.
5. Execute previewed job explicitly. Hardware mode additionally requires the
   physical-command checkbox. Progress identifies the current estimated step;
   current pose and encoder/model versus commanded TCP speeds remain visible.
6. Stop/hold cancels the remaining job and uses the shared powered hold. Recovery
   does not resume or replay an old job; plan again. Closing an active job window
   requests Stop instead of silently abandoning execution.

Any pose, ordering or speed edit invalidates the local execution token. The server
also checks fresh held/measured start, target revision, model/scene fingerprints,
preview expiry and single-use consumption. Failure of any later step retains no
partial executable job. New jobs cannot execute concurrently with commissioning
moves. Grip commands are explicit manual commands, not automatic pen pickup.
With the current profile, Grab closes at 1800 µs for one second and then turns
PWM off without opening. Execute waits for the pending grip interval to finish;
status shows grip completion/PWM off. Release commands 1200 µs.

## Files and CLI

Schema version 1 has `job_id`, `name`, optional common `settings` and ordered
`steps`. Each step has a unique `step_id`, `name`, `kind` (`stroke` or `pen_up`)
and `point_set` using the existing portable point-set schema. A local file may
instead reference `point_file` relative to itself; clients expand those references
before calling the server. The server accepts inline data only and opens no
job-selected paths or URLs. Saved jobs contain no execution token.

```bash
job check src/pinchy_jobs/examples/01_two_air_strokes.json
job plan src/pinchy_jobs/examples/01_two_air_strokes.json --out /tmp/job-preview.json
# After reviewing the resulting token/preview, use the window or existing CLI:
ros2 run pinchy_motion pose execute PLAN_ID
```

The shortcut `job` comes from `connect.sh`; `ros2 run pinchy_jobs job` is identical.
Planning uses `pinchy_motion_interfaces/srv/PlanJob` at `/pinchy_motion/plan_job`.
Execution, Stop and recovery retain the existing interfaces. Job lifecycle and
step timing appear in `/pinchy_motion/status` under `job` and in `JOB_EVENT` logs.

## Initial scope and limits

The job limit is 64 steps (raised from 16 on 2026-12-06 for drawing parts), 512 input waypoints, 1 MB JSON and the existing
12000 aggregate trajectory-sample / 300-second run budget (each dispatched
motion retains its 3000-sample / 120-second cap). Complete-job planning has
a 900-second ceiling while each tracing stage retains its existing 45/360-second
budget. A job that exceeds a limit is rejected whole, without hidden splitting.
These are bounded initial local jobs, not unlimited SVG programs.

Continuous polyline/spline/spline-axis point sets are supported. Stopped pose
visits and fixed-TCP commissioning rotations are not imported as drawing steps.
Sharp corners require explicitly separate strokes/lifts or user-selected curves.
Physical contact-tagged jobs remain disabled in hardware until qualification.

SVG parsing/surface mapping, HTTPS retrieval, teammate AprilTag registration,
automatic pickup and measured drawing/contact quality remain separate roadmap
work. The new window and local job lifecycle do not close complete-stroke
reliability or product acceptance. See [roadmap](implementation_roadmap.md).
