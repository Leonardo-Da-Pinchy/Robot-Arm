# Agent handoff: Cartesian point and waypoint checkpoint

> November 13: the demo checkpoint is retired. Use the
> [final-product roadmap](implementation_roadmap.md) for current scope, full
> status and HTTPS/AprilTag integration. The [MoveIt handoff](moveit_handoff.md)
> and [Cartesian guide](cartesian_control.md) describe the implemented pose layer. This file remains the technical map
> of the established control stack; its checkpoint-only task list is historical.

Updated November 24, 2026. Read this first, then inspect the linked code and
repository. This file records technical decisions; the final-product roadmap
is the authority for current statuses and ordering. It is a starting map,
not a substitute for checking the implementation and working-tree changes.

## December 5: force monitor and ordered complete-run jobs

Read [runtime design, configuration and limits](force_runtime_and_ordered_jobs.md).
`pinchy_force` is the single ADC acquisition/logging owner, automatically started
by the shared planning application for motion/jobs. It publishes fresh raw/filtered
voltage, debounced contact and provisional load bands; logs correlate job, TCP,
speeds and joints. Both windows show closer/further/hold advice. Persistent
`calibration/pressure.json` is **unqualified**; these are voltage bands, not Newtons.
Automatic force motion is **not implemented/enabled**: the current controller's
whole trajectory must not be preempted for each ADC sample. Preserve its timing
and shared writer until a combined bounded correction controller is qualified.

A job is one entire run with an ordered operation list. Schema 2 adds pickup,
grab/release/wait alongside continuous strokes/pen-up moves. Preview is atomic;
execution dispatches whole strokes and non-motion operations in order. Nominal
pickup uses rack seated-nib TFs, bounded downward insertion, optional contact stop,
server-owned timed grip, then exact reverse extraction. Early-stop branches are
validated before Grip; external Stop is never cleared. Physical pickup remains
gated by `calibration/pickup.json`, model-bound installed collision/stop-distance
qualification and qualified pressure thresholds. No rack coverage is claimed.
Automatic pen return/storage remains a follow-up for unattended multi-pen changes.

The board now selects complete runs and imports bounded, same-origin HTTPS job
manifests read-only under a provisional contract. Real endpoint/auth/payload and
claim/status lifecycle remain pending owner/team input. No remote writes, arm,
PWM or GPIO output commands were issued in this implementation. Existing saved
Grab 1800 µs/1 s/off, Release 1200 µs, no-ramp behavior is retained.

## December 5: original grabber profile restored by owner

Owner explicitly requested the original shared motion/jobs profile:
`calibration/grabber.json` now restores bounds 1200–1800 µs, Grab 1800 µs
for **one second then PWM off**, Release 1200 µs, **no slow ramp**.
Both physical entry points already use this same file; no launcher/control-stack
rollback was needed. The later 1400/1800, three-second, 300 µs/s profile is backed
up as `calibration/grabber.before-owner-restore-20261205.json.bak`.
This supersedes that profile, not the December 4 V2 geometry integration.
The live server was not restarted or commanded; restart the application normally
to load the restored profile. Single-writer ownership and safety interlocks remain.

## December 5: December 4 V2 hand integrated

The owner now authorizes **Plate 38 / Key 1** from the December 4 V2 archive.
Read [current hand integration](hand_v2_integration.md). The shared wrist mount
is verified geometrically, body meshes/TCP are updated, six-joint chain and
base/rack/camera are preserved, and the ±200° wrist override remains. Standard
Sharpie axial reach is now 166.548 mm (formerly 151 mm); physical nib/compression
remain unmeasured. Bare-face datum is still (0,−87,18.8) mm, so a guarded table
signature migration preserves all raw contacts/fit and activation with backup.
Old EE-deferral/151 mm statements below are historical. The Mini frame is
historical analysis-only; this bundle has no updated Mini datum. No live hardware
restart or physical movement was performed.

## December 4: selective December 2 assembly import

Read [current selective import](assembly_2026_12_02.md). Base/rack/camera visuals,
collisions and fixed frames are updated; the owner explicitly deferred the new
EE. Existing hand/TCP/inertias, positioning chain, calibration and ±200° wrist
override remain. Platform/four-object meshes and native base CAD are cataloged;
existing tag IDs/layout remain until new placement is configured. The accepted
table's measurements are preserved by a guarded signature-only migration with
backup; runtime signature checks are unchanged. No live hardware restart or
physical motor movement occurred. Older assembly notes below are historical.

## December 3: camera view and connected force sensor

The platform tracker now has a separate image-subscriber Qt window, opened by
default with tracking; `ros2 run pinchy_perception camera_view` reopens just the
view on the current ROS domain. No second camera owner or control writer is
started. The connected A0/10 kΩ/DF9-16 divider responded to manual pressure and
release. Unloaded voltage reads about 3.41 V against configured 3.3 V; supply
verification and force calibration remain pending. This supersedes the older
unconnected-sensor notes below. See [validation](validation/camera_adc_2026_12_03/validation.md).

## November 24: peripherals, local jobs and supplied assembly

The previous working tree was committed as `6dcb6dc` before this work. New
implementation remains reviewable in the working tree. Read
[grabber PWM](grabber_pwm.md), [standalone ADC](force_sensor_ads1115.md),
[local job window](job_executor.md) and [assembly/camera integration](assembly_2026_11_24.md).
Complete four-step jobs and the separate Qt window pass mock and real-driver/PTY
execution using the shared controller/Stop gateway. This does not implement
HTTPS/SVG/AprilTag registration or close the complete-stroke coverage gate.

The standard Sharpie is now the nominal active TCP: holder `(0, −0.151, 0.0188)` m;
old proxy/149 mm statements below are historical. Six joint mappings, saved
limits and safety behavior are unchanged. Supplied T-base, FS90 hand, D455 optical
and pen-hole frames are integrated. D455 RGB tags use `camera_color_optical_frame`.
Camera factory internal extrinsics were queried without starting a stream;
printed mount calibration remains pending. No physical motor/PWM was commanded.
PWM boot pinmux requires operator sudo/reboot and calibrated grip widths. The ADC now responds at
0x48 after wiring; the owner clarified the pressure sensor is not connected,
so sensor response and force calibration remain unverified.

A 38.1 mm hypothetical robot raise passes complete strict-normal circle and
eight-step square job previews at 4–18 mm/s, plus full square execution on the
saved-limit mock controller; original tabletop files/placement are retained.
Numerical height/Mini results and remaining teammate inputs are in the assembly
guide; full job/fixture/physical qualification still needs work. See
[current validation](validation/peripherals_jobs_2026_11_24/validation.md).

## November 24: horizontal paper targets and speed readout

Latest follow-up: the owner recaptured wrist flex at −93.96° to +91.23°.
Fresh strict-normal circle/square previews still fail to connect full paths.
A fixed 5°-tilted circle passes full mock planning at 4–18 mm/s, with only
0.16° wrist-flex reserve; square tilt witnesses are numerical only. No physical
execution or normal-cone feature implementation occurred. The seven-step
[complete-stroke reliability work plan](complete_stroke_reliability.md) is linked
from roadmap step 12 and is the current priority before general SVG readiness.
The earlier statements below about deferring wrist review describe the prior
checkpoint; current saved bounds and new analysis supersede that part.

[Paper examples](tabletop_paper_examples.md) preserve the owner's exact 100 mm
circle/square targets at X=204.335 mm, Y=0 (139.7 mm beyond current CAD front
feet), using 4–18 mm/s. The square uses four straight sides and separate 10 mm
lifts, per owner preference. Current saved wrist limits have not admitted these
tabletop previews. The owner chose to retain placement and review wrist travel
later; do not widen limits, raise the base or substitute an easier target.
All files are 5 mm air traces, not contact qualification. Table height and feet
remain CAD assumptions pending actual measurements/new base geometry.

The panel now shows [current and commanded TCP speed](cartesian_control.md#live-tcp-speed-readout)
from read-only feedback/reference telemetry. Position-only encoder estimates
use a 0.2-second window; stale data is unavailable. Mock and real-driver/PTY
tests pass. No physical motor moved or live hardware process restarted.

## November 22: TCP range implemented and estimated operating caps

The owner authorized completing optional bounded TCP timing. It is implemented
through point-set save/load, CLI, panel, PlanPath, whole-stroke search and shared
execution. Existing files default to fixed speed. Enable **Use TCP speed range**
and set explicit minimum/maximum; example **08** uses 4–18 mm/s on the larger
imaginary cylinder. Complete mock and real-driver/PTY runs pass all 59 interior
waypoints without interior stops, at selected joint caps of 30/180. The smaller
loop also passes full mock planning/execution at 3–12 mm/s and all 39 interior
waypoints. See [usage and constraints](bounded_speed_proposal.md)
and [validation](validation/moveit/bounded_speed/validation.md).
This supersedes the November 19 range TODO below; historical entries remain
for context. The physical halfway tracking pause remains unresolved, and no
physical motion or live hardware restart was performed.

The coupled CAD/manufacturer-curve estimate gives 102.14349 deg/s and
408.57397 deg/s² before the owner's subtraction. Applying 10 in each unit,
rounding down, and retaining the old 90/360 floors gives **92.14 deg/s and
398.5 deg/s²** software ceilings. Defaults remain 30/180; raw motor profile
1000/64, startup ramp, saved position calibration and safety behavior are
preserved. These are conditional performance estimates, not physically proven
safe limits. See [calculation and limitations](estimated_operating_limits.md).
Use the next normal startup for model/hardware changes and reopen planner/panel
together for the updated PlanPath interface. Step 12 coverage and physical
verification remain open.

## Current handoff entry: drawing feasibility

Start with the canonical [implementation roadmap](implementation_roadmap.md),
then read [motion feasibility](motion_feasibility.md) before changing motion
planning. Step 11 now has whole-stroke optimization plus explicit starting-configuration
selection with a collision-planned pen-up approach; the two recorded broad cases
pass modeled timing at 3 mm/s and 20 mm/s² ramps under default joint caps, but
broader coverage and physical qualification remain unresolved;
step 12 is the drawing-feasibility gate. Keep IK/continuity ahead of other
feature work per the current owner priority. The earlier checkpoint table below is
historical, not the current task list.

The [continuous cylinder test](continuous_cylinder_test.md) now provides a
41-point, two-inch air loop at 3 mm/s. It passed live controller reference-speed
checks through every interior waypoint on mock and a real-driver/PTY emulator.
All three nominal collision scenes have passing central loops and separately
checked 10 mm retracts. The [wider endpoint study](validation/feasibility/nominal_surfaces/validation.md)
still leaves coverage unresolved. Step 11 is software-complete at this dry-run
level; step 12 remains open. No physical motor moved or live hardware restarted.

November 17: [example 07](continuous_cylinder_test.md#larger-faster-example)
adds a 76.2 × 76.2 mm surface oval at strict 7 mm/s on the same nominal cylinder
with an explicit lower imaginary placement and matching pedestal scene.
Complete mock and driver/PTY runs pass all 59 interior waypoints at cruise;
this does not establish physical speed or full coverage. The explicit
`spline_axis` mode smooths pen direction; existing spline files are unchanged.
[Execute latency](execute_latency.md) now reuses collision validation only for
the identical checked trajectory/model/scene, retaining fresh start, scene,
feedback and safety checks. Request-to-moving-reference was 0.31–0.38 s for
that roughly 1,936-point example. Reopen planner and panel after the build;
no live hardware restart or physical movement was performed.

November 19: [speed diagnosis](cylinder_speed_investigation.md) distinguishes
high-speed wrist-rate rejection from a recorded physical halfway tracking pause.
The controller command remains continuous in that recorded pause; the downstream
cause is unresolved. Do not claim backlash or firmware as proven. At that checkpoint an optional
[TCP speed range](bounded_speed_proposal.md) was TODO only. The November 22
entry above supersedes that status following later owner authorization.

November 19 follow-up: the owner authorized a **90 deg/s joint ceiling** across
the saved profile, shared contract/model and driver; the selected default stays
30 deg/s. The larger loop now passes 18 mm/s / 80 mm/s² on complete mock/PTY
stacks. No physical maximum is qualified. Endpoint-ramp tests do not show a
halfway ramp. New nonblocking goal-register telemetry and the enriched recorder
are ready for an operator-run physical loop; the physical halfway pause remains
unfixed pending that evidence. See [follow-up](cylinder_speed_investigation.md#follow-up-owner-approved-90-degs-ceiling).
Use the next normal startup to load hardware/model changes; do not hot-restart a
powered arm or claim that a planner-only restart loads the new hardware cap.

The [expanded step-12 gate](validation/feasibility/surface_gate/validation.md)
now includes three proposed non-overhanging support scenes, nine complete
boundary/height paths and six full-system mock/PTY executions with actual
retract execution. All pass at strict 3 mm/s. Read its exact tested regions;
endpoint grids alone are not coverage. A necessary wrist-reach bound rules out
part of the current-placement front-180° request. Physical geometry and a
placement/tool or coverage decision remain necessary; do not check off full
coverage or change the active TCP/limits to manufacture it.

The latest investigation reproduced a continuous trace failing even though its
exact intermediate target had collision-checked IK in another configuration.
That original diagnostic supplied no connected path. A subsequent
[whole-stroke planner follow-up](stroke_planning.md) now selects and validates
complete candidates and their explicit pen-up approaches for those cases; the
historical failure evidence remains preserved.
Singularity sensitivity and joint-range concerns also remain. Full front-180°
drawing coverage is unqualified; narrow software timing success is not physical
qualification. The owner has now selected [nominal object dimensions](nominal_geometries.md);
placement, fixtures and supported drawing coverage remain unqualified.

The [investigation](motion_feasibility.md) links code, repeatable commands, plots,
exact failure witnesses and validation results. Use its failing cases for future
whole-stroke planner work. Preserve the shared model/controller, powered Stop,
thermal confirmation and default speed behavior. Do not expand physical joint
limits or automatically reposition the real arm to resolve planning failures.
The current working tree contains substantial uncommitted work: inspect and
preserve it. No physical motion or automatic restart occurred during the latest
investigation.

## Objective and latest owner decisions

The checkpoint is a physical arm that accepts an end-effector pose or ordered
poses in a known frame, uses IK and collision-aware planning, executes the
motion, and reports actual progress, success, failure and safety holds.

**November 13: use `pointer_tip`, the end of the current RViz pointer, as the
temporary end-effector point.** The owner authorized this proxy while only the
single servo-mounted attachment is installed. Its physical endpoint is not
measured; do not describe the nominal modeled pen tip as a calibrated empty
holder opening. Final pen length, nib offset and compression remain deferred.
See [tool frames](tool_frames.md).
The owner reports that physical robot motion now looks good. This establishes
basic operation, not measured positioning accuracy or completion of every
load/thermal/fault test.

The owner attributes the visible stepping mainly to very slow operation. That
is an observation/working explanation, not a confirmed diagnosis. During normal
continuous paths, maintain approximately constant end-effector linear speed
through intermediate points, above a minimum useful speed to be measured.
Do not stop at every sampled point. Define the operating speed, threshold and
allowed variation in mm/s at the active tool frame. Starts, ends, intentional
pauses, approach/retract, corners and safety stops need explicit exceptions.
Respect path geometry, allowed corner blending, collisions and joint limits;
report sections that cannot meet the requested speed. See the detailed
[continuous-speed requirement](point_motion_plan.md#8-add-ordered-waypoints-with-clear-path-semantics).

Camera/AprilTags, object registration, SVG processing, drawing contact and the
browser workflow follow this checkpoint. The design report is a baseline;
handwritten IK, full dynamics and every equation in it are not prerequisites.
Use the existing control stack and configure MoveIt 2 for runtime IK/planning.

## Ordered checkpoint status

| # | Status | Task |
| --- | --- | --- |
| 1 | Complete | Identify motors, adapter, supply, Jetson and ROS environment. |
| 2 | Complete | Assign/label IDs 1–6 and verify persistence after power cycling. |
| 3 | Complete | Individual servo and two-/six-servo chain bench tests; owner-confirmed passes. |
| 4 | Complete | Assemble the arm and integrate the supplied CAD 4 six-joint model. |
| 5 | Captured | Joint zeros, directions and initial usable limits, including corrected motor-2 zero. Physical accuracy still needs cross-checking. |
| 6 | Working | Mock and real ros2_control, joint feedback, trajectory execution, RViz and sliders. |
| 7 | Implemented | Interactive zero/hold startup, speed/acceleration controls, motion recording and torque-preserving runtime safety holds. |
| 8 | Partly qualified | Owner accepts basic assembled-arm motion. Complete measured loaded holding, temperature, Stop, fault and recovery qualification. Do not treat emulator tests as physical qualification. |
| 9 | Software implemented | Active `pointer_tip` at owner-approved RViz endpoint; physical attachment agreement and final pen calibration remain unmeasured. See current roadmap. |
| 10 | Remaining | Establish measured joint operating limits, useful end-effector speed range, minimum continuous-path speed and positioning tolerance. Current selectable maxima are not certified physical limits. |
| 11 | Remaining | Create MoveIt configuration: six-joint group, base/tool frames, IK solver, limits and reviewed self-collision setup. |
| 12 | Remaining | Add table/fixtures to the planning scene; connect execution to the existing trajectory controller and safety-hold status. |
| 13 | Remaining | Add point/pose interface: frame, position, orientation policy, preview, execution and clear results. |
| 14 | Remaining | Validate mock point planning, including unreachable, colliding and out-of-limit requests. |
| 15 | Remaining | Execute nearby physical holder-tip poses repeatedly and measure error; verify Stop/hold. |
| 16 | Remaining | Add ordered waypoints; distinguish visiting poses from following a Cartesian path. |
| 17 | Remaining | Time continuous paths for approximately constant tool speed through intermediate points, with explicit exceptions/blending. |
| 18 | Remaining | Demonstrate a physical pose sequence and short free-space path; verify accuracy, progress/results, invalid-path rejection and recovery. |

**Practical next work:** verify the implemented Cartesian pose workflow on the
physical arm, then add continuous paths under the shared contact-speed policy. Continue targeted physical qualification
alongside that work; do not repeatedly redo completed bench setup or block on
an unknown future pen offset. MoveIt configuration and a Cartesian pose package now exist; see the
[MoveIt handoff](moveit_handoff.md) for implementation and pending physical checks.

## Pending hardware update (November 13)

The owner is redesigning the base with wings integrating a marker holder and
camera holder, and will provide updated geometry and exact mounting transforms.
See the [pending-base note](implementation_roadmap.md#pending-base-redesign--owner-follow-up).
Do not assume these transforms are available or overwrite measured calibration.
The moving holder TCP remains a separate step from fixed base/camera mounting.

## Hardware and calibration

- Jetson Orin Nano; Ubuntu 24.04/aarch64; ROS 2 Jazzy.
- Six Feetech STS3215-12V servos, raw model 777, position mode 0,
  resolution 1, single-turn encoder 0..4095; shared TTL bus at 1 Mbaud.
- URT-2 USB adapter. Stable path:
  `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79078770-if00`.
- Owner-verified supply: SANSUN 12 V / 5 A. This label does not establish
  continuous assembled-arm power capacity.
- IDs 1–6 map to `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`,
  `wrist_roll`, `pen_pitch`, respectively. Joint six is a positioning axis,
  not a separate gripper; there is no seventh motor.
- [Actual calibration](../calibration/arm.json) is the source for current
  zeros, signs, bounds, captured evidence and operating settings. Do not copy
  example calibration over it or overwrite owner measurements. Its persistent
  `calibration_confirmed` is deliberately false; guided startup creates a
  temporary confirmed handoff profile after establishing all six zero holds.
- Current ROS profile: raw servo speed cap 500, acceleration cap 32, torque
  limit 1000/1000; per-joint velocity ceiling 30 deg/s. GUI selectable maxima:
  30 deg/s and 180 deg/s²; these are also the defaults, subject to profile caps.
  GUI trajectory limits and servo raw register values are different quantities.

## Active tool frame

The runtime model now includes **`pointer_tip`**, an identity attachment to the
preserved CAD `pen_tip` frame at `(0, -0.149, 0.0188)` m relative to
`pen_holder_link`, with roll π/2. Its +z points outward along the modeled tool.
A cyan visual dot marks it. `tool0` stays at the sixth-axis origin.

[Active tool configuration](../src/pinchy_description/config/active_tool.json)
records the explicit RViz endpoint proxy and `physical_tip_verified: false`.
The owner permits this reference while only the single servo-mounted attachment
is installed. Its actual endpoint is not established by the available model.
Use `pointer_tip` for upcoming MoveIt configuration; measure the physical
attachment and update geometry/TCP together before claiming real-tip accuracy.
Model/FK and mock/emulated TF checks passed; no physical motor moved.
See [tool-frame definition and inspection](tool_frames.md).

Read [CAD/model notes](cad4_model.md), the
[source URDF](../src/pinchy_description/cad/cad4/iteration_2_cad_4_arm.urdf),
[source MJCF](../src/pinchy_description/cad/cad4/source/cad4_model.xml),
[holder measurements](../src/pinchy_description/cad/cad4/source/cad4_holder_measurements.json),
[assembly measurements](../src/pinchy_description/cad/cad4/source/cad4_assembly_measurements.json),
[joint transforms](../src/pinchy_description/cad/cad4/joint_transforms.csv) and
[model generator](../tools/build_arm_model.py) before changing generated geometry.

## Current startup and safety contract

For a fresh terminal, [connect.sh](../connect.sh) prepares USB access, the servo
venv, ROS and workspace sources, and helper commands. It does not move motors:

```bash
./connect.sh
arm
```

`source ./connect.sh` prepares the current Bash shell; `./connect.sh -- arm`
does setup and launches the interactive startup in one invocation. Missing
port permissions can prompt for sudo. `--no-port --domain 0` supports mock/ROS
work without USB. Venv packages are selected by wrappers, not global activation,
to keep ROS Python imports working. [Setup tests](../tools/test_connect.py)
use disposable PTYs and mocked privilege escalation.

After setup, normal ROS commands are available. The interactive physical
workflow has a separate ROS entry point:

```bash
ros2 run pinchy_bringup start_arm
```

Its [thin wrapper](../src/pinchy_bringup/scripts/start_arm) keeps terminal input
attached and invokes the same guided startup with the servo venv. Unlike the
low-level `hardware_control.launch.py`, it performs zero/hold and creates the
temporary reviewed session automatically; do not manually toggle persistent
calibration confirmation simply to bypass that workflow.

The underlying startup can also be invoked directly once dependencies/access
are ready; it sources ROS for its own child processes:

Run from `robot_software/`:

```bash
.venv/bin/python tools/start_arm.py --hardware
```

The terminal dashboard needs one **s** keypress to arm automatic capture.
It visits IDs 1–6 sequentially. The selected joint must be inside its saved/CAD capture interval and stationary
for one second. The extra startup window defaults to ±100°, clipped to saved/CAD bounds.
It moves to zero and holds; earlier holds stay powered. Yellow means locking,
green means locked. The dashboard shows the selected joint’s actual capture
interval (saved operating range clipped to CAD bounds, with the retained tiny
zero-settling allowance), with the reason for waiting.
Small stationary encoder jitter is tolerated; continuous drift is not auto-captured.
**l** captures immediately only when armed and inside that interval; it never
bypasses bounds. **p** pauses capture; **q** aborts/releases. `--plain`
provides the older Enter-per-joint prompts.

Zeroing uses a 0.1125 rad/s ramp (about 6.45 deg/s), 1.5× the previous
startup ramp, subject to the joint velocity cap and catch-up pauses. Startup raw
servo caps are at most speed 150 / acceleration 8, independent of ROS operating
caps. RAM torque allowance is set and verified before enabling a motor; the
saved 1000 setting already permits 100%, so software cannot increase it further.

The [shared startup policy](../src/pinchy_description/config/startup_policy.json)
allows shoulder/elbow feedback to settle within 19 encoder ticks (about 1.67°,
below the existing 0.03 rad controller arrival tolerance); other joints retain
10 ticks. This applies consistently to Python startup, C++ adoption and ROS
handoff acknowledgment. Commands remain at the saved calibrated zero and
reported positions remain real feedback. It addresses the recorded 17-tick
shoulder catch-up pause; it does not recalibrate zero or prove sufficient loaded
torque. Excessive lag/stall, bounds, power and thermal checks remain active.
Support the arm during startup if it cannot lift itself; physical loading,
mechanics, supply and torque qualification still belong to roadmap step 8.

The default capture interval uses a ±100° window clipped to each joint’s
saved/CAD range. `--max-start-degrees 25` selects a narrower window;
`--max-start-degrees 180` permits the full saved/CAD ranges within that cap. A maximum
10-tick settling corridor around zero permits tiny inward corrections at an
operating boundary. Both the plain prompts and dashboard use the same interval.
A wider window does not increase speed, torque or joint limits. Startup's
single-joint zeroing is **not MoveIt collision planning**; support the arm and
keep the whole zeroing sweep clear before arming automatic capture.

After all six holds, the script transfers serial ownership to ROS without
releasing torque and opens RViz/sliders. Default physical ROS domain is 42.

Live `/arm_safety/held_positions` telemetry now uses a nonblocking realtime
publisher handoff; DDS publication runs on its background thread. It must never
be moved back to synchronous per-cycle publication in the motor write thread.
A 326 ms idle-startup write overrun triggered the stalled-period guard after the
original synchronous publisher was added; transport blocking is the suspected
cause. Keep actual feedback-age/stalled-loop guards enabled.

November 13 velocity behavior: finite, in-range command steps are now
**rate-limited rather than latched off**. Shared six-joint progress respects the
configured speeds; invalid numeric/position targets and hardware health/timing
faults still hold. Joint goal tolerance is now 0.03 rad (~1.72 deg), preventing
a modest settling residual from repeatedly aborting commissioning moves. This
is not a Cartesian accuracy claim. See [hardware control](hardware_control.md).

Critical owner requirement: **ordinary runtime faults must block movement
while retaining existing powered holds, rather than deliberately dropping a
gravity-loaded arm.** The driver latches new goal writes off, publishes
`HOLD: ...` on `/arm_safety/status`, and requests trajectory pause. The GUI
disables Send. Cooling does not resume movement. After correcting the cause,
press **Stop / hold** to discard the old move and recover without restarting.
The reset service requires four healthy feedback sweeps and a replacement hold
at the last accepted hardware command. Startup failures still require rerunning
startup. A fault during Python-owned startup likewise retains
established holds pending explicit release. The handoff checker preserves
holds if ROS reports a safety latch during transfer.

At >=60 C, temperature is rechecked via direct and block reads plus status.
Two agreeing cool rechecks can clear an isolated high sample. Otherwise four
consecutive suspect checks latch the hold; a valid cool check resets the
counter before it latches. Four checks are not four seconds. Real alarms and
other runtime faults can trigger a hold immediately. The underlying transient
temperature anomaly is unresolved; observed examples include 70/70/36 C in
successive requests. Do not claim it is proven harmless sensor noise.

GUI **Stop / hold** pauses trajectory progression, installs a constant hold
goal, then resumes only that constant goal. It avoids the controller's ordinary
cancel path, which caused a commanded-position jump to lagging feedback.
A lagging motor may still settle toward the frozen command.

**Explicit shutdown/deactivation, q or Ctrl+C can release torque.** Support the
arm first. Firmware protection, communication/power failure and mechanical
problems cannot be solved by a software hold guarantee. A hot motor can keep
heating while held. Keep the motor power disconnect available. Bench tools
often release torque on completion and are not substitutes for assembled-arm
startup. Only one process may own the servo serial port.

## Runtime interfaces and files to inspect

| File/interface | Responsibility |
| --- | --- |
| [Startup CLI](../tools/start_arm.py), [dashboard](../tools/startup_dashboard.py) | Interactive sequential capture, ramp/hold, safety handling and ROS handoff. |
| [Calibration CLI](../tools/calibrate.py), [guide](arm_calibration.md) | Read-only zero/direction/limit capture and `--id 2 --step adjust-zero`; preserve measured data and backups. |
| [Hardware launch](../src/pinchy_bringup/launch/hardware_control.launch.py) | Calibration injection, 50 Hz control, session adoption and motion recorder. |
| [C++ plugin](../src/pinchy_hardware/src/feetech_system.cpp), [header](../src/pinchy_hardware/include/pinchy_hardware/feetech_system.hpp) | Radians/ticks, checked serial packets, six feedback transactions per sweep, confirmed goal readback, duplicate-goal suppression, guards and fault latch. |
| [Controller configuration](../src/pinchy_bringup/config/arm_controllers.yaml) | Joint-state broadcaster and six-joint trajectory controller. |
| [Sliders](../src/pinchy_bringup/scripts/joint_sliders.py) | Joint targets in radians; speed/acceleration in degrees; duration estimate; quintic endpoints; Stop/hold and safety gating. |
| [Handoff checker](../src/pinchy_bringup/scripts/startup_ready.py) | Checks this session's model/controllers/feedback; distinguishes safety hold from normal readiness. |
| [Motion recorder](../src/pinchy_bringup/scripts/motion_monitor.py) | Records output, measured position, error, reference velocity and scaling; separate ROS process, no serial connection. Prints its log path, normally `/tmp/pinchy-motion-<PID>.jsonl`; bounded rotation. |
| [Mock launch](../src/pinchy_bringup/launch/mock_control.launch.py) | Explicit mock control and optional RViz/sliders. |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory`, six joint names, radians and timed points. |
| `/arm_controller/controller_state` | Controller reference, actual feedback and output command; use output to maintain command continuity. |
| `/joint_states` | Measured joint positions for TF/RViz/planning. |
| `/arm_safety/reset` | `std_srvs/Trigger`: explicit recovery after four healthy sweeps and a synchronized replacement hold; the GUI orchestrates this through Stop / hold. |
| `/arm_safety/held_positions` | Transient-local stamped `sensor_msgs/JointState`: last adapter-accepted command in the six-joint order, published during normal writes and latched on fault; Stop/recovery uses this rather than an upstream target ahead of the limiter. |
| `/arm_safety/status` | Transient-local `std_msgs/String`: `READY` or latched `HOLD: ...`. Future motion clients must honor it; action acceptance alone does not prove motion is permitted. |
| `/arm_controller/speed_scaling_input` | `control_msgs/msg/SpeedScalingFactor`; 0 pauses, 1 resumes. The backend latch blocks writes even if another client publishes 1. |

Sliders currently send a single joint move with explicit start/end position,
zero velocity and zero acceleration at both endpoints. They derive duration
from selected speed/acceleration and per-joint limits. The controller samples
the quintic trajectory every 20 ms; the in-process hardware plugin sends binary
servo packets when encoder targets change. This single-move interface does
**not** implement continuous Cartesian waypoint speed control.

## Verification and safe development

The real user has verified loose-motor tests, assembled slider motion and basic
physical operation. Emulator tests cover startup/ownership, conversion, guards,
lost replies, thermal confirmation, powered fault latches, Stop under lag,
GUI limits, motion recording and subsequent movement. Raised operating limits
are checked with targeted emulated tests; the faster zeroing ramp passed focused mock tests.
These do not establish loaded accuracy, useful minimum speed, thermal duty or
long-run physical reliability. Do not label those complete without measurements.

Relevant tests: [ROS integration](../tools/test_ros_control.py),
[startup](../tools/test_start_arm.py),
[C++ driver](../src/pinchy_hardware/test/test_feetech_system.cpp),
[calibration](../tools/test_calibrate.py),
[protocol diagnostics](../tools/test_servo_diagnostics.py),
[Python bus emulator](../tools/servo_bus_emulator.py),
[model tests](../tools/test_arm_model.py), and
[CAD validator](../tools/validate_cad4_model.py).

Build/test from `robot_software/`; these tests use mocks/pseudo-terminals:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select pinchy_hardware
colcon test-result --test-result-base build/pinchy_hardware
/usr/bin/python3 -m unittest discover -s tools -p test_ros_control.py
.venv/bin/python -m unittest discover -s tools -p test_start_arm.py
.venv/bin/python -m unittest discover -s tools -p test_calibrate.py
```

Coordinate physical motion tests with the operator. Check repository status
before edits and preserve existing work; do not assume all modifications are
committed. Follow [AGENTS.md](../AGENTS.md): README is general overview/setup,
not progress, results or checklists. Startup must remain an interactive terminal
workflow, not instructions that only exist in a Markdown checklist.

## Supporting references and historical caveats

- [Point-motion plan](point_motion_plan.md): architecture, IK/path semantics,
  continuous tool speed and milestone acceptance. Its older status table is
  superseded by this file.
- [Broader roadmap](implementation_roadmap.md): later drawing/perception/UI work.
- [Hardware inventory](hardware_inventory.md), [older control handoff](control_handoff.md),
  [hardware-control guide](hardware_control.md): hardware provenance and earlier
  commands. Some older assembly/calibration status, 20 Hz timing and automatic
  fault-release descriptions are outdated; current code and this handoff apply.
- [Single-servo guide](servo_bench.md), [chain guide](servo_chain.md),
  [temperature guide](servo_temperature.md), [ROS bench guide](ros_motor_bench.md),
  [mock guide](mock_control.md): setup and unloaded-test background.
- [Archived validation](validation/): model and earlier control artifacts; they
  do not qualify newer physical settings or the future holder-tip frame.
- [Offline calculations](../../calculations/README.md),
  [URDF importer](../../calculations/urdf_import.py),
  [IK backends](../../calculations/ik_backend.py): engineering exploration, not
  the configured runtime IK/control path. Some assumptions are illustrative or
  refer to earlier arm models. Do not require rewriting this math before MoveIt.
- [Original design report](../../18_500_Capstone_Design_Report.pdf),
  [design slides](<../../Design Presentation - Leonardo Da Pinchy.pptx>),
  [proposal slides](<../../Proposal Presentation - Leonardo Da Pinchy.pptx>):
  background, not proof of implemented behavior or measured performance.

Explore the repository as needed and update this handoff when decisions change.

The sliders now show live estimated encoder speed/acceleration alongside position.
**Motion graphs / recordings** compares planned and measured position/speed, can
overlay the last ten moves and export CSV. See [hardware control](hardware_control.md)
for the estimation window, recording limits, and fault-recovery behavior.

## Connected peripheral follow-up — November 24

ADC bus 7/address 0x48 now responds and completed 600 conversions. The owner
clarified that the force sensor is not connected; floating-input variations are
not pressure evidence. The owner connected the standalone FS90 and authorized
unloaded tests. Pin 33 peripheral mode is now enabled following an explicit
SFIO fix to the Jetson-IO setup helper. Hardware attempts remained disabled:
a fresh zero-period initialization defect is fixed, and operator diagnostics
confirmed the remaining 50 Hz enable failure uses a 408 MHz PLLP clock.
The helper now stages a combined SFIO + 19.2 MHz CLK_M overlay, tested against
the actual boot DTB in disposable files. Operator root apply/reboot is pending;
no physical servo motion is yet verified and PWM output is off. No six-axis arm
commands were sent. See [physical report](validation/peripherals_jobs_2026_11_24/physical_connected/report.json).
The owner still wants the combined grabber/ADC/job/CAD/camera/reachability summary
after completing available physical peripheral tests.

### Successful physical peripheral checkpoint

The clock fix is now loaded: operator reports PWM5 19.2 MHz / clk_m, and the
live pin is SFIO output. Hardware ROS commands at 50 Hz succeed. The owner
confirmed visible movement of the standalone unloaded FS90 during the
1500→1600→1400→1500 µs test; output was explicitly disabled afterward.
Actual grab/release endpoints still require attached-linkage calibration.
ADC communication at bus 7/address 0x48 also passes after reboot. The pressure
sensor remains disconnected and untested. No six-axis arm motor was commanded.

### Loaded grabber heat incident — current state

Owner confirmed 1200–1800 µs travel after 2000 µs interfered with the EE. During
a loaded 1800 µs hold the owner reported slight buzzing, then a really hot case.
It was returned to center on request, then PWM explicitly disabled once heat was
reported. Readback enable=0; the owned peripheral test server was stopped and
servo 5 V disconnection requested. Grab/Release endpoints were cleared in the
saved profile (prior values backed up); the recorded travel window remains but
is not a qualified loaded-hold range. No more powered tests until cooling and
mechanical/current inspection. No six-axis arm command was sent.

## Current owner-selected grip and startup defaults

The owner confirmed passive wedging/friction after a brief grip is sufficient
for the intended writing setup. Current saved `calibration/grabber.json` uses
bounds 1200–1800 µs, Grab=1800, Release=1200, **grab_pwm_seconds=1.0**.
Grab now runs for one second then disables PWM without an opening command;
continuous loaded holding is superseded after reported overheating. Server-owned
steady-clock cutoff survives client exit and ordinary arm faults, repeated Grab
cannot extend it, and normal shutdown during a pending Grab disables output.
Raw Pulse remains a commissioning command. Earlier endpoint-revocation/continuous
hold entries above are historical. Drawing-load retention still needs physical
verification; no automatic pen pickup is implemented.

Grab/Release buttons and status are added to both joint-slider and Cartesian
testing windows using the same single PWM service. Same ROS domain and server
are required. Startup capture now defaults to **±100°**, clipped to saved/CAD
ranges, per the latest owner request. The previous no-extra-window default is
historical. `--max-start-degrees` still overrides the extra cap. No operating
bounds, calibration, startup speed or powered-hold behavior were changed.
The TF frame pairs are explained in [tool frames](tool_frames.md#why-the-tf-tree-contains-several-related-frames).

## Shared application startup — motion and jobs

`ros2 run pinchy_motion start_motion` now automatically starts the saved-profile
grabber server after the same guided capture/zero/hold and ROS handoff. New
`ros2 run pinchy_jobs start_jobs` calls that same physical startup with `--jobs`,
then opens the full job application. Both use the common planner/grabber launch
composition, same ROS domain, current ±100° capture and 1800 µs/1 s/PWM-off grip.
Headless startup still starts the backend. No automatic grip pulse is sent.
Preflight checks saved profile, SFIO output, CLK_M servo clock and absence of a
duplicate grabber server before opening the motor port. `--no-grabber` explicitly
opts out; `--grabber-calibration PATH` overrides the shared file.
`job_ui.launch.py` remains window-only for attaching to an existing session;
`jobs.launch.py` is the full job application layer and `mock_jobs.launch.py`
adds mock control to it. No second six-joint writer is introduced. Actual
physical sessions were not started during launcher validation; tests use mock
controllers or generated motor PTYs.
Build, 29 composition/peripheral tests, 39 startup tests and a complete mock
job execution passed; see [shared startup validation](validation/shared_application_startup_2026_11_24/validation.md).

### Reload correction — November 25

Live diagnosis found the grabber server READY but rejecting Grab because the
previous session retained a valid 1200 µs Release waveform and the application
launcher did not enable adoption. Both full startup entry points now pass
`grabber_adopt_existing:=true`. The backend retains exclusive writer locking,
50 Hz/profile validation and lazy ownership: no startup waveform change.
Existing running servers need a normal session restart to receive this setting.
No physical actuation or session restart was performed during diagnosis.

### Measured cylinder example — November 25

Example 11 and job 02 now use the owner's 84.1375 mm diameter/height cylinder
on a 31.75 mm platform, retaining example 08's 76.2 mm unwrapped circle and
4–18 mm/s / 80 mm/s² timing settings. XY [400,100] mm, table Z=−2.4 mm and
the platform footprint remain assumptions. See [measured cylinder test](measured_cylinder_test.md).
Only the tabletop circle remains in active examples; the square/lifts/grouped
square job are retired to the historical tabletop validation bundle. No live
scene, saved joint bounds or physical motors were changed.

Example 12 / job 03 add a 60 mm circle on the same measured cylinder, now
centered at X=400 mm/Y=0, with the circle at mid-height and 0° (nearest face).
Matching `front_cylinder_platform_dry_run.yaml` shares the assumed table datum
and platform footprint. Example 11 remains intact; speeds remain 4–18 mm/s
and 80 mm/s². Geometry/file/UI tests pass; full-path planning and physical
execution at the new placement remain unqualified. No motors were moved.

### Live cylinder height recheck and raised air paths

Owner reports both physical circles near/overlapping the platform. Read-only
live inspection confirmed the expected pen_tip/pointer_tip transform and exact
unraised file Z ranges in submitted requests. At the held endpoint, controller
reference TCP Z=71.418749 mm versus feedback/model Z=61.166665 mm: **10.252085 mm
low**. Shoulder/elbow errors were about 1.34°/1.22°. This proves an encoder/model
tracking discrepancy at that posture, not physical nib accuracy or the entire
circle's tracking error. Live scene was generic floor only, not the supplied
cylinder/platform scene. Physical TCP/table/zero/load effects remain unresolved.

Per owner request, examples 11/12 and jobs 02/03 now add **+25.4 mm Z** as a
clearly labeled raised air-test offset. Original dimensions, XY, normals, sizes
and speeds remain; physical collision objects are not shifted. These air loops
extend above the cylinder and are no longer vertically centered writing paths.
Lowest modeled tips are 2.40625 inches / 2.72515 inches above the assumed table.
Reload and replan to replace any old queued data. Original files and read-only
live evidence are archived under
`docs/validation/cylinder_height_recheck_2026_11_25/`. No physical commands,
live scene changes, joint bounds or controller tolerances were modified.

## November 29 wrist stop and table-teaching proposal

Owner reports wrist roll physically stops toward downward use, including by
hand unpowered; confirmation of physically disconnected 12 V versus torque-off
is pending. No software limit expansion or remount was performed. Review actual
interference before deciding whether horn/link re-indexing or a mount reversal
would improve full tabletop strokes and downward pen pickup/retracts.

Owner proposes flush contact of the bare EE face at multiple table locations.
Record this under roadmap 13/13a: a separate read-only ROS capture workflow,
verified rigid contact-face frame, actual joint feedback, spread/fit-quality
checks, RViz plane preview and explicit saved table-plane/scene activation.
This is a design proposal, not an implemented executable. See
[table/wrist proposal](table_plane_calibration_proposal.md). No motor commands,
live scene changes or joint/TCP calibration edits were made.

## Explicit free drive and confirmed wrist tabs — November 29

Owner identified physical tabs on wrist roll / joint-six holder. The motor's
encoder wrap is distinct from these assembly stops and cable clearance; no tabs,
URDF bounds, calibration or servo EEPROM were changed. Current driver mapping
remains bounded and non-wrapping. A wider finite arc needs verified clearance,
updated geometry/ranges and appropriate indexing; software limits cannot protect
torque-off manual cable winding. Prefer relocating physical stops over relying
only on commanded limits. See [free drive and wrist travel](free_drive.md).

Both Cartesian testing and job windows now expose shared Start/End free drive.
The same hardware writer releases torque only after explicit support confirmation
and a paused/stationary/healthy handshake; encoder reads continue. End replaces
the abandoned trajectory with a measured-pose hold, preloads/verifies all goals
while off, then enables torque and unpauses. No automatic relock or old-goal
replay. Free-drive faults retain the explicit-release mode and require healthy
feedback plus an explicit End. Normal powered Stop/thermal recovery is unchanged.
A running physical driver needs the normal session restart to load this change;
no physical session was restarted or commanded during development.

Table-plane teaching remains **on-demand**, never a normal-startup popup. The
capture/fitting/activation tool is still a proposal, separate from the now
implemented manual positioning mode. No physical table calibration is claimed.
Build and 55 C++/ROS/Qt tests pass, including both-window generated-PTY free
drive/relock, faulted relock, existing powered recovery and complete mock job
execution. One parallel setup timeout was rerun alone without weakening the
existing fault guard; see [validation](validation/free_drive_2026_11_29/validation.md).

## November 29 owner-authorized 400° wrist, table tool and free-drive correction

**MANDATORY MODEL OVERRIDE:** owner removed wrist-roll tab and requested
−200°…+200°. Only wrist roll is expanded. See
[the authoritative override and startup guide](wrist_roll_400_degrees.md).
`AGENTS.md`, `src/pinchy_description/HARDWARE_OVERRIDES.md`, generated URDF header
and `config/joint_limit_overrides.json` record it; the model builder reapplies
it after CAD import. Other joint geometry/limits remain unchanged. The old
profile is backed up before the owner-selected wider bounds were saved.

Native multi-turn absolute position mode is required in addition to host
unwrapping; modulo single-turn goals alone are insufficient. After verifying
all six torques off and bus ownership, the configuration-only helper changed
ID 5 max-angle register 4095→0 and phase 12→28, preserving min=0, position-mode
0, resolution 1, homing offset 85 and all unrelated phase bits. EEPROM lock
readback=1; position remained1747, goal0, torque0. No goal, speed or torque
command was sent. Other motors were not configured. This supersedes older
statements that no EEPROM settings had changed. No physical range sweep occurred.

Startup capture now defaults to **±120°**, clipped to saved/model bounds.
The wrist selects a nearby native zero branch; after all zero holds the owner
must press Enter in the startup zero-verification display, confirming definite untwisted CAD zero. The session carries this
anchor. Driver tracks modulo crossings, checks native signed absolute feedback,
rejects lost/reset turns, and inhibits automatic recovery/reanchoring. Its joint
remains bounded, not continuous. Endpoint tick rounding is inward at ±200°.

Latest physical free-drive session log had speed scaling0 and repeated accepted
hold goals without subsequent scaling1; it contained no servo Safety HOLD.
This narrows the lockup to an incomplete handoff, not a demonstrated thermal
fault. End now lets JTC adopt the replacement hold while hardware remains
torque-off/suppresses writes, then requests a fresh pause before preloading and
relocking. Phase/result logs and visible free-drive fault reasons were added.
The original log did not record enough internal phase data to prove every detail
of the physical failure; new tests cover this handoff and timeout behavior.

**Table plane…** in both windows opens the implemented capture tool only on
demand; `ros2 run pinchy_motion table_plane` is standalone. Editable contact
candidate (0,−87,18.8) mm in holder coordinates is the CAD front face around the
pen exit. Operator verification/removing pen/repeatable spring seating are
required. Tool captures stationary actual feedback, fits/rejects poor data,
previews points/normal/patch, saves separate real/mock profiles with signatures,
and explicitly activates the shared collision patch, invalidating previews.
Matching activated profiles reload quietly; mismatch blocks readiness.
No actual table plane or physical Sharpie calibration was fabricated.
See [table teaching](table_plane_calibration.md).

Final verification includes native signed multi-turn ROS/JTC relocks at both
ends of the 400° envelope, two consecutive free-drive runs, table scene/profile
tests, powered startup handoffs and existing driver/calibration regressions.
The repeat run exposed an acceptance/feedback callback race; phase changes are
now serialized, with a forced-order regression. Actual physical read-only
startup preflight passes; all six torques remain off. Physical range/relock and
table accuracy still require operator verification. See
[recorded results and configuration readbacks](validation/wrist_plane_2026_11_29/validation.md).


## Follow-up: integrated Enter verification and hardware relock rollback

Zero verification is now **inside** the live zeroing dashboard before ROS handoff:
a large bold/reversed VERIFY ZERO / PRESS ENTER banner retains the six-joint
status table. Plain startup has the same bordered Enter prompt. Queued old Enter
input is discarded while queued abort requests remain honored. No literal ZERO
word is required. Actual zero holds/health are checked while waiting and again
on confirmation. A wide session cannot be created without explicit verification.

The owner's next physical log reached the driver and failed with Unexpected
servo torque state, then retries failed the healthy-feedback requirement. This
is distinct from the earlier controller handoff stall. Generic old error text
did not identify the motor or whether the mismatch occurred before/after enable.
The driver now stages/verifies each axis's current-pose goal before enabling
that axis, accommodates goal-write activation during explicit End, polls exact
torque state for a bounded 150 ms and retains all health/movement checks. Every
failed free-drive transition rolls all axes back off with verification, including
failures before the old final-enable try block; this prevents mixed-state retry
deadlock. Outside free drive, existing powered fault behavior is unchanged.
New errors identify motor ID, expected/observed torque and cleanup result.

Generated-PTY tests cover refused enable with successful cleanup/retry, goal-write
activation, normal health faults, both UI windows, and relock at both ±200° ends.
Zero tests cover the full dashboard flow and bold Enter/abort behavior without
new motion during confirmation. No physical motor or firmware commands were sent
for this follow-up. See [recorded results](validation/relock_zero_confirmation_2026_11_29/validation.md).


## RViz graphics startup recovery

The November 29 owner session reached planning but RViz aborted in NVIDIA OpenGL
with an OGRE index-buffer allocation error. Explicit Mesa/llvmpipe opened the
unchanged scene. The planning supervisor now logs RViz output and retries once
with Mesa for that specific error, preserving intentional closes and all control
processes. Software rendering costs CPU; this does not change planning or safety.
See [evidence and verification](validation/rviz_graphics_2026_11_29/validation.md).


## Horizontal measured table and joint-limit verification

The owner taught ten contacts and confirmed the table/robot are parallel. Their
original XYZ/joint-feedback samples are retained; the selected fit fixes normal
to +Z and averages Z to −5.543838 mm (RMS 3.380622 mm, max deviation 5.231466 mm).
The original tilted profile is backed up. The tool defaults to horizontal mode
with a visible 6 mm maximum contact-deviation threshold; tilted/local mode keeps
the 2 mm default. These are acceptance thresholds, not physical accuracy claims.
The activated horizontal profile replaces the example floor on next startup,
using the old floor footprint; edges remain unmeasured and the robot origin,
configured fixtures and raised cylinder air examples remain unchanged.

Joint 6 is pen pitch (saved −0.703125°…+99.140625°, encoder 1280…2416); only joint
5 wrist roll uses the expanded ±200° range. New adapter tests explicitly reject
pen-pitch lower/upper overshoot, ±360° and NaN before any grouped goal write and
verify the powered hold remains latched. These tests do not qualify mechanical
endpoints or a physical full-range traversal. See the
[calibration file inventory](calibration_files.md) and
[results](validation/horizontal_table_joint_limits_2026_11_29/validation.md).
No physical motor/torque/firmware commands were sent for this follow-up.


## December 1: complete-job planning latency

The owner reported the front-cylinder job taking about 80 seconds; the actual
log confirms 81.60 seconds, with substantial timing/collision/finalization work
after IK. A private calibrated-mock benchmark measured 65.98 seconds before and
40.07 seconds after with RViz enabled same-point numerical-system reuse, batched FK/Jacobian checks,
and exact mathematical-extrema reuse. Sample density, geometric/speed tolerances,
limits, whole-stroke requirements, Stop and shared motor ownership are unchanged.
The current owner's running planner retains the old imported code until normal
restart; no physical commands were sent. Complete reliability/coverage and further
latency work remain under step 12. See
[benchmark and regressions](validation/planning_latency_2026_12_01/validation.md).


## December 1: RGB platform tracker

Implemented `pinchy_perception`, reusing the standalone demo's rectification
function and pyapriltags. Owner-confirmed tag size 23.8125 mm; top-down IDs:
NNE=12, NNW=13, ENE=11, ESE=10, WNW=14, WSW=15; SSE/SSW unknown and excluded.
+X east/+Y north-front/+Z up, origin plate top center. The STL front face is
150 mm wide and depth is 177.5 mm, not the initially reversed axis assignment.
Active nominal layout is `calibration/platform_tags.yaml`; edge inset 3 mm and
vertical centering remain unmeasured, `layout_verified: false`. Camera mounting
remains unverified. No guessed physical calibration is claimed.

Node publishes joint-PnP platform pose, existing-frame base composition when
available, quality/stale status, one observed-platform TF and finite-life STL
markers. It does not command arm/grabber, change collisions, load an attached
object, or retarget drawing. Use `--platform-tracking` on both normal launchers;
standalone `ros2 launch pinchy_perception platform_tracking.launch.py` attaches
to an existing stack. Mock applications force synthetic camera input.

The connected D455 passed a final 15-second run with 111 valid camera frames and
111 platform pose messages using 12/13; acquisition global-time stamps are used
when aligned. Physical registration remains explicitly unqualified. Unit/rendered
tag, ROS stale/loss, both-app composition and shared-launch regressions passed.
Attached-object loading is now separate roadmap 18a. See
[guide](platform_tracking.md) and
[evidence](validation/platform_tracking_2026_12_01/validation.md). No motor or
PWM/firmware command was issued in this follow-up.
