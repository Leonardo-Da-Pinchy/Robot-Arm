# Roadmap implementation notes

These are supporting details for the numbered rows in the canonical
[roadmap](implementation_roadmap.md), not a separate status or task list.
Status and ordering belong to the roadmap; these notes preserve implementation
caveats, ownership boundaries and pending measurements from its expanded rows.

## Step 1: Motor setup

Hardware inventory and six unique motor IDs; individual and chained motor tests, labels and power-cycle checks.

## Step 2: Assembly and calibration

Assemble the arm, integrate CAD 4, and record joint order, zeros, directions and initial bounds. Model/TCP accuracy still needs measurement in later steps.

## Step 3: ROS control

Real and mock ros2_control; measured joint states, trajectory action, RViz and six-joint sliders. Owner successfully used the physical workflow in demos; bringup is complete for starting MoveIt.

## Step 4: Startup and safety

Guided sequential zero/hold startup, operating speed/acceleration controls, live readouts, planned/measured graphs, recording, Stop/hold and explicit runtime fault recovery. Finite command-rate excesses are limited without a safety latch; defaults are 30 deg/s and 180 deg/s², with current selectable caps of 92.14 deg/s and 398.5 deg/s² ([conditional estimate](estimated_operating_limits.md)). Live target telemetry uses a nonblocking worker and stamped updates. Physical fault/duty qualification remains in steps 8 and 23.

## Step 5: Scope and objects

Owner selected a 100 × 100 mm flat panel; an 80 mm outside-diameter × 100 mm tall cylinder/cylindrical mug, handle away; and a concave quarter pipe with 100 mm inner radius, 100 mm axial length and 90° span, with 3–5 mm wall if printed. See [nominal geometries](nominal_geometries.md). Placement, supported drawing regions, pen, artwork limits, accuracy, speed and runtime acceptance remain undecided/unqualified.

## Step 6: Team interfaces

Agree both integration contracts with the server and AprilTag teammates. Obtain example payloads and recorded pose samples so development can proceed with fakes.

## Step 7: TCP definition

Defined `pointer_tip` at the modeled pointer endpoint, with an active-tool profile, visible marker, geometry/FK checks and mock/emulated ROS TF validation. Owner authorized this temporary proxy; physical endpoint/model agreement remains unmeasured in step 8, and actual pen calibration is step 13. See [tool frames](tool_frames.md).

## Step 8: Hardware qualification

Owner decision, November 15, 2026: accept this milestone as complete for moving
forward. Retain accepted bench work, assembled operation and captured ranges.
Outstanding load, tracking, useful-speed, temperature/power, accuracy/repeatability
and Stop/recovery measurements move to verification steps 23–24. Closing this
milestone is not a claim that all physical qualification measurements passed.
Startup capture-window feedback and shoulder/elbow settling tolerance are
implemented; selectable GUI limits remain settings rather than certified
physical operating limits. Final pen/TCP calibration remains step 13.

## Step 9: MoveIt setup

Added `pinchy_moveit_config`: live calibrated model/limits, six-joint `arm` group, KDL plus bounded multi-start IK with explicit exact-pose/pen-direction/position modes, OMPL planning, reviewed adjacent-only self-collision exclusions, example floor and existing-controller mapping. Live goal handles, numerical input bounds, approximate reach samples and optional collision geometry are visible; floor placement remains unmeasured. Shared RViz view and hardware protections retained. Final base-wing/fixture geometry remains pending from the owner; reconcile it before physical planning near those parts. See [MoveIt handoff](moveit_handoff.md).

## Step 10: Poses and saved points

Owner decision, November 15, 2026: accept the functional pose/saved-point
workflow as complete for moving forward. Continue improvements throughout the
project. This acceptance does not certify physical accuracy, repeatability,
fixed-TCP drift, loaded duty or every fault/recovery scenario. Those measured
checks remain in steps 23–24; final pen/TCP calibration remains step 13.
The retained implementation details below describe evidence and limitations,
not additional conditions for reopening step 10.

Implemented synchronized live XYZ/RPY fields/RViz handles and CLI plus typed plan/execute interfaces: explicit IK constraints, preview-only planning, optional straight TCP LERP/SLERP transit with partial-path rejection, checked timed paths, explicit execution, current pose/progress, powered Stop/cancel and recovery. Mock/emulated validation covers rejection and execution; the new guided entry preserves holds through planner startup on a fake bus. Measured physical pose/orientation/repeatability checks remain pending, using the temporary pointer proxy with its unmeasured attachment offset. Pen-up queues now default to collision-planned destination routing and share alternate-configuration retries with point moves; stale input results are cleared. Added measured/model TCP capture, saved/loaded point sets, read-only queue snapshots and a checked fixed-TCP rotation test mode with examples; the seven-point session queue is saved. File/queue workflows and rotation execution passed mock/PTY tests; the ±3° rotation example showed about 0.066 mm modeled TCP drift, not measured physical accuracy. See [point sets](point_sets.md). See [Cartesian guide](cartesian_control.md) and the [reported queue replay](pen_up_queue_replay.md).

## Step 11: Continuous strokes

Ordered waypoint queue, typed PlanPath service and JSON CLI; continuous free-twist IK, polyline/explicit spline traces and OMPL visits, full collision/trajectory validation, preview and existing powered execution. Mock contact timing holds modeled TCP speed through samples with explicit pen-up ramps; sharp contact corners, incomplete paths and infeasible speed are rejected. Physical contact remains disabled until pen/surface qualification; measured speed/variation and loaded operation remain pending. Added whole-stroke joint optimization and explicit alternative-start search with a checked pen-up approach. Both recorded broad arcs now pass modeled timing at an explicitly requested 3 mm/s and 20 mm/s² TCP ramps under default joint caps; this does not qualify faster speeds or full drawing coverage. Explicit contact endpoint ramps are supported; short ramp-only strokes are reported. Broader posture/geometry and physical qualification remain the priority; see step 12 and the [stroke contract](stroke_planning.md). See [ordered paths](cartesian_paths.md).

Continuous air-test software is now complete at the documented level. The
[41-point two-inch cylinder example](continuous_cylinder_test.md) runs as one
trace at 3 mm/s, retaining normals and a 5 mm stand-off. Live controller
references passed mock and real-driver/PTY execution through all 39 interior
waypoints (2.986–3.012 mm/s). `enforce_tcp_speed` rejects hidden slowing and
interior sharp-corner stops. Interior-witness backward/forward search now joins
complete branches before validation. Collision transport retains every original
sample in small batches; strict bounds, scene/model snapshots, powered Stop and
replay rejection remain. See [validation](validation/feasibility/nominal_surfaces/validation.md).
Physical contact remains disabled; actual nib speed/accuracy remain unmeasured.

The Cartesian planning display now reports elapsed time, current stage, known
check/sample counts and stage-only percentage/ETA, with search attempts and
indeterminate stages where totals are unknown. Both saved 41-point plane and
cylinder requests passed real panel/mock service checks. See
[planning progress](planning_progress.md); no planning or safety checks are relaxed.

## Step 12: Drawing feasibility

The current ordered follow-up is the [complete-stroke reliability work plan](complete_stroke_reliability.md).
It connects measured geometry (13/13a), whole-stroke selection/optimization and
full-operation validation (11–12/16), then representative SVG and physical
acceptance (15/17/23–24). The November 24 updated-wrist/normal-tilt analysis is
recorded there. Optional normal tolerance remains deferred; no implementation
or physical motion is authorized by the analysis. Earlier coverage studies
below retain their stated scope and do not close this work.

Prioritize continuous drawing feasibility before job integrations. A current-model study found posture-dependent nearby failures, a continuation failure with a valid broader IK witness, singularity sensitivity, side-normal range concerns and broad-arc timing failures; front-180° coverage is not established. Read [motion feasibility](motion_feasibility.md), use the selected [nominal geometries](nominal_geometries.md), verify the real TCP/wrist ranges, and establish object frames/placement, seating, solid collision geometry and fixture clearances. Two historical broad-arc regressions now pass whole-stroke selection at 3 mm/s with 20 mm/s² ramps and default joint caps; full-region coverage and a physically useful speed remain unqualified. Extend checks across the selected geometries, placements, alternate starts and complete drawing/lift paths. See the [stroke contract](stroke_planning.md).

Added opt-in nominal collision scenes: upright panel, solid cylinder and a
closed, conservatively faceted concave quarter-pipe mesh, each with an assumed
fixture and the unchanged example floor. All three two-inch loops plus their
separately checked 10 mm normal retracts pass at 3 mm/s; 35/35 central endpoint
witnesses were found for each. The larger endpoint study found 36/65 cylinder,
36/45 plane and 36/45 quarter-pipe witnesses. Finite unresolved samples are not
impossibility proofs; endpoint witnesses are not connected-path coverage.
The longer search confirms lowest-row `nominal_fixture/pen_holder_link`
collisions on all three assumed fixtures, plus unresolved cylinder side normals
near saved pen-pitch limits. These are hypothetical placements, not measured
final hardware. Keep this gate
open for placement/fixture confirmation, supported regions and complete paths
beyond those witnesses. Step 14 still owns general artwork mapping and lifts.

Expanded follow-up: three proposed support scenes now clear the lower-row
holder collisions without removing collision checking or changing the objects,
floor, TCP or joint limits. Pedestal endpoint results are 45/65 cylinder and
45/45 each for plane/quarter pipe. All nine complete lower/upper/vertical paths
and their exact-end retracts pass strict 3 mm/s preflight, with independent FK.
Six full-system executions on mock/real-driver PTY (wider cylinder arc and saved
plane/pipe loops, each backend) also execute their retracts and reject replay.
The tested cylinder interval is **−75°…+45°**, not symmetric ±60° at this offset
placement. Plane full width and pipe full 90° are tested at five heights over a
90 mm interior axial span; these witnesses do not guarantee arbitrary artwork.
A necessary geometry bound excludes current-placement +75°/+90° cylinder poses
by 19.28/61.03 mm of wrist reach even with unrestricted joints/free twist.
A finite 58-placement sweep and a 48-start coupled placement/configuration
optimization found no exact three-endpoint full-180 witness. Neither is a
global impossibility proof. Keep the
physical gate open for actual setup measurements and a reviewed placement/tool
change or explicit owner coverage decision. See [expanded evidence](validation/feasibility/surface_gate/validation.md)
and the installed `examples/surface_feasibility` point sets. No physical motor
moved; original uncommitted work and baseline scenes are retained.

## Step 13: Pen calibration

The owner reports that the taught table looks accurate (December 3). Record
this as visual acceptance of the table setup, not an independent measured
accuracy result. Table teaching is accepted for proceeding; actual table edges,
pen calibration and quantitative verification remain separate.

Install the actual pen, calibrate tip/axis and holder compression/contact offset, update active tool visuals/collision geometry and check compliance. Prove repeatable contact without bottoming out. Encoder position is not a force measurement.

## Step 13a: Base and end-effector updates

The November 24 supplied CAD is integrated into the shared model: T-base, hand,
standard Sharpie TCP, D455 body/color/depth optical and three pen-hole frames.
Six calibrated positioning joints and saved bounds are retained. See
[assembly integration](assembly_2026_11_24.md) for nominal versus measured data,
collision limitations, Mini/height study and teammate measurements still needed.
Base/end-effector CAD and shared-model integration are complete (step 13a).
Physical fit/clearance and the legacy tab mesh are verification items, not
unimplemented model integration. Nib seating/compression remains in step 13;
camera-to-base calibration and the suspected angular offset remain in step 18.
Loaded/physical qualification remains in steps 23–24.

December 4 import of the December 2 bundle updates only base/camera geometry and
camera/rack fixed frames. The current EE, Sharpie/Mini TCP and inertias remain
unchanged by owner request; its future revision is deferred. The ±200° wrist
limit override is reapplied last. New platform/four-object CAD is cataloged for
step 18a. Existing tag IDs/layout are retained until the new placement is taught.
See [selective import and file locations](assembly_2026_12_02.md).

December 5: the owner authorized the **December 4 V2 / Plate 38 / Key 1**
EE. It is now integrated from the correct archive using verified shared mount
geometry. Standard Sharpie nominal axial reach is 166.548 mm; the base/camera,
positioning chain, inertias/limits and ±200° override remain. The bare-face datum
is unchanged, with a guarded signature-only table migration and backup. Earlier
EE-deferral notes are historical. Mini/physical nib/compression/mass remain
unqualified. [Current integration](hand_v2_integration.md).

## Step 13b: Grabber servo programming

Software is implemented: one sustained 50 Hz kernel PWM writer, ROS Grab/Release,
CLI and job-window commands, no startup pulse, explicit disable, retained grip
on arm faults and normal process exit. Inspected Orin Nano maps physical pin 33
to PWM5/controller 32c0000. Root boot pinmux and the 19.2 MHz PWM5 clock are now configured, and the owner
confirmed standalone servo movement. Attached-linkage pulse/endstop calibration
remains operator work; mock endpoints cannot actuate hardware. See [guide](grabber_pwm.md).
An unloaded physical servo test passed; automatic pen pickup is not implemented.

December 4: the owner confirms **December 4 V2 / Plate 38 / Key 1** is installed, although the
URDF EE update remains deferred. Existing Release drove into its stop; that
preset is now unconfigured pending calibration. Slow pulse ramps are implemented
in the existing PWM owner. New endpoints, powered holding and signal-off
retention still need physical qualification. [Investigation](grabber_open_hand_troubleshooting.md).

The owner subsequently accepted the supported-pen **1800 µs / three seconds /
PWM Off** grip sequence on Plate 38 / Key 1; saved as Grab. Release calibration,
drawing-load retention and thermal/duty qualification remain open.
The owner subsequently confirmed 1400 µs fully open (1450 was still partly
covered). Release is saved at 1400 µs, with the operating envelope narrowed to
1400–1800 µs; the old 1200 µs command is excluded.

## Step 13c: Force-sensor ADC and drawing pressure

December 7 follow-up: [calibration and control](force_calibration_and_control.md)
implements capture through the shared ROS ADC owner, assembly/circuit-bound
axial estimates, optional measured-force supervision and an offline normal-force
reference experiment. Sensor-age/debounce fixes and preview identity binding
retain fail-closed supervision. Installed known loads and the real-time combined
trajectory/force backend plus correction-corridor validation remain unfinished;
no physical calibration or contact permission is inferred from software tests.

ADS1115 plus DF9-16 is implemented as a standalone reader/calibration script,
not a control dependency. Pins 3/5 use I2C-7, ADDR grounded selects 0x48; power
and pull-ups are 3.3 V. The connected ADC now acknowledges address 0x48 and completes conversions.
On December 3 the connected 10 kΩ/A0 divider responded to manual presses and
release. Unloaded A0 reads about 3.41 V versus configured 3.3 V; measure supply
and resolve that discrepancy before load calibration. No newtons are reported
until calibrated. See [physical evidence](validation/camera_adc_2026_12_03/validation.md).
See [circuit and commands](force_sensor_ads1115.md). The owner now requests drawing-pressure sensing and an implementation design.
[Pressure/tilt analysis](drawing_force_and_pen_tilt.md) covers the mechanical
load path, monitoring, bounded feedback through the shared controller and
qualification. This is design only: no force-control implementation is enabled.
Resolve the supply discrepancy and calibrate the installed assembly first; the
rear-contact pickup stop remains optional.

## Step 14: Surface mapping

Generate surface-following poses from simple 2D lines/curves for the selected plane, convex cylinder and concave quarter pipe, preserving surface distance and the correct surface normals. Add approach, contact, pen-up travel, stroke transitions and retract. Allow only intended pen-tip contact; keep holder/arm/fixture collision checks.

The proposed optional travel-following tilt is documented in the
[pressure/tilt design](drawing_force_and_pen_tilt.md). Generate a continuous
orientation field for the whole stroke, retain axial twist freedom and verify
IK/timing/contact-point shifts before execution. No tilt or normal-cone policy
has been implemented or silently substituted for strict-normal drawing.

## Step 15: SVG import

Parse the supported SVG subset, units/viewBox/transforms and artwork placement; sample native curves to an explicit geometric tolerance, preserve stroke boundaries/corners, and validate unsupported elements and input limits. Reject invalid jobs with clear reasons.

## Step 16: Job executor

The separate `pinchy_jobs` window/CLI implements local point-set validation,
complete-job preview, explicit Execute, progress and shared Stop/recovery.
Four-step jobs and offscreen window executions pass mock and real-driver PTY
regressions. Later-step failure rejects the entire job; no partial execution,
replay or automatic restart. See [guide](job_executor.md). Registration, SVG,
HTTPS, persistent remote queue/acknowledgments and full product integration
remain pending; time-based step progress is not force/contact verification.

## Step 17: Physical drawing

Draw from a local file on the fixed cylinder: start with dry runs, then single lines, curves and multiple separated strokes. Measure the marks and tune TCP, contact, mapping and operating speed.

## Step 18: AprilTag integration

The owner authorized wrapping the existing in-repository detector. Platform-only D455 tracking, quality/stale status, TF and RViz are now implemented; see [platform tracking](platform_tracking.md). Confirm installed tag positions and camera/base calibration with the teammate. Binding validated pose snapshots to plans and reacting to moved/lost registration remain pending. Attached-object selection/loading is a separate step 18a.

The owner reports a slight apparent camera offset, possibly angular; magnitude
and cause are unknown. Keep this as an open step-18 calibration item: compare
independent physical references against camera/base TF and observed platform
pose, distinguish camera mounting/extrinsics from tag-layout or display error,
and measure the correction before changing any transform. No offset has been
estimated or applied from the visual observation alone.

## Step 19: Registration testing

Verify registration against independent physical references over several placements and reseatings. Define behavior for occlusion, stale updates and detected movement during a job. A changed pose invalidates a preview/plan; never change the drawing frame underneath an executing trajectory.

## Step 20: HTTPS client

Implement the Jetson HTTPS bridge: retrieve/claim a job, download artwork/settings, validate and stage locally, report preview/readiness/progress/results, and consume Start/Stop/cancel requests. Protect against duplicate execution, reconnect/retry errors, partial downloads and stale jobs. Use a fake server until real endpoints are ready.

## Step 21: Browser workflow

Connect the finished browser/server workflow: upload, object selection, scale/placement, preview, explicit Start, status/progress, Stop and rejection details. Existing canvas/SVG submission is a starting point. A browser Stop must reach the existing ROS hold mechanism.

## Step 22: End-to-end integration

Complete the end-to-end path: browser → HTTPS server → Jetson job → AprilTag registration → validated drawing trajectory → real motors, with status/results back to the server/browser. Demonstrate an entire job without terminal commands per stroke.

## Step 23: Verification

The owner deferred remaining step-8 measurements to verification on November 15.
Record loaded shoulder/elbow lifting and holding (droop/stall and tracking),
useful TCP speed and acceleration including low-speed smoothness, independently
measured accuracy/repeatability and model/TCP agreement, sustained temperature
and supply/current behavior, and physical Stop/hold and explicit recovery under
representative loading. Emulator results qualify software behavior, not these
physical measurements. Final measured acceptance remains step 24, and installed
pen/TCP calibration remains step 13.

Validate failures and repeatability: invalid/oversized artwork, unreachable/colliding paths, tag loss/movement, HTTP disconnects/duplicates, servo faults, Stop, power loss and process restart. Establish supported stop/recovery behavior and verify interrupted jobs do not auto-run again.

## Step 24: Final acceptance

Final measured acceptance and handoff: repeated drawings across placements, accuracy/speed/contact/duty results, documented limits, one normal operator entry point, dependency/config versioning, persistent job records and a reproducible final demo/runbook.



## Startup refinement — November 17

Owner requested faster zeroing and clarified removal of only the extra ±90°
capture cap, retaining saved/CAD limits. Default ramp is now 0.225 rad/s
(~12.9 deg/s), capped by configured joint velocity. Automatic capture still
requires one second still after arming. Raw startup servo caps 150/8, torque
allowance, health checks, tracking/stall pauses, prior powered holds and handoff
remain unchanged. Optional `--max-start-degrees` can add a smaller window.
See [startup validation](validation/startup/2026-11-17/validation.md).


## November 17: Execute latency and larger/faster cylinder

Execute previously repeated dense collision validation after a successful
preview. Exact trajectory/model/scene fingerprints now permit reuse of that
validation while retaining fresh readiness, actual-state collision, start,
scene and pre-dispatch Stop/cancel checks. Final gateway/transport plus eight
mock/PTY integration checks pass, including thermal hold recovery. See
[implementation](execute_latency.md) and
[results](validation/moveit/execute_latency/validation.md).

Example 07 adds a 61-point 76.2 mm oval at strict 7 mm/s, versus 50.8 mm and
3 mm/s before. Nominal cylinder dimensions and default joint caps are retained;
it explicitly uses a lower hypothetical placement and its matching scene.
Both complete mock and real-driver/PTY executions pass all 59 interior input
waypoints at cruise; Execute starts the moving reference in 0.31–0.38 s.
Smooth direction interpolation is an explicit new `spline_axis` mode; old
files retain their semantics. See [usage](continuous_cylinder_test.md#larger-faster-example)
and [validation](validation/feasibility/fast_cylinder/validation.md).
This refines step 11 without closing step 12: full coverage, actual placement,
fixture/tool agreement and physical contact/speed qualification remain open.
No physical motors moved or existing live hardware processes restarted.


## November 19: speed diagnosis and optional range TODO

Higher requested TCP speed can fail timed joint rates after geometric IK has
succeeded. Example-07 replay at 18 mm/s / 80 mm/s² needs about 67 deg/s wrist-roll
velocity against the 60 deg/s cap; the physical-session search log also rejects
on wrist-roll velocity. The older smaller example has additional direction
interpolation acceleration spikes. See the [diagnosis](cylinder_speed_investigation.md).

An existing physical 14 mm/s recording also shows a distinct halfway feedback
pause while controller output keeps moving. It is not an intentional planned
stop in that recording. The downstream cause is unresolved; do not declare
backlash, firmware, driver behavior or a mechanical cause proven. Record adapter
applied targets and external observations in operator-coordinated verification
(step 23). No physical movement or tuning was commanded for this investigation.

The owner asks to remember optional TCP speed bounds but **not implement yet**.
Added this as a step-11 TODO: explicit minimum/maximum, smooth look-ahead timing,
preserved path/normal and joint constraints, no interior stops or hidden drops
below the minimum, and reported endpoint-ramp exceptions. Solve timing on a
complete geometric branch rather than rerunning IK at every possible speed;
benchmark cost and validate line quality later. See the [proposal](bounded_speed_proposal.md).


## November 19 follow-up: 90 deg/s and tracking instrumentation

The owner requests 90 deg/s maximum joint velocity, retaining the default
30 deg/s. Updated the shared contract, six-joint URDF, saved profile (with backup)
and C++ validation together. The 18 mm/s / 80 mm/s² larger loop now passes full
mock and driver/PTY execution. Position calibration, acceleration maxima,
startup zeroing ramp, thermal confirmation and powered fault handling remain.
Software timing success is not physical speed or tracking qualification.

Explicit tests show both circle interiors retain cruise speed, with ramps only
at the whole-stroke endpoints. The downstream physical pause remains unresolved;
nonblocking servo-goal readback telemetry and a joined recorder are implemented
to isolate it on the next operator-run example. Read-only analysis leaves old
missing observations unknown. Step 23 must retain physical reversal/tracking
verification; no physical motion was commanded for this work. See
[results](validation/moveit/joint90_tracking/validation.md).

Bounded-speed timing remains a TODO, not implemented. Expected overhead is small
per candidate relative to whole-stroke IK; total runtime may improve by avoiding
rejected candidates. Drawing quality, smooth acceleration and useful minimum
speed are practical drawbacks to test. See the [proposal](bounded_speed_proposal.md).


## November 22: completed bounded TCP timing and conditional caps

The owner subsequently authorized implementation, superseding the November 19
TODO. Range mode now preserves explicit min/max through panel, files, CLI and
PlanPath; selected full geometric branches receive smooth constrained timing,
then shared JTC, geometry, normal, speed and collision validation. No hidden
minimum relaxation or stops at interior samples are allowed. Existing fixed
mode remains the default. Example 08 (4–18 mm/s) passes complete mock and
real-driver/PTY execution at all 59 interior waypoints, with Stop/cancel,
scene invalidation, single-use preview and thermal-fault regressions retained.
See [usage](bounded_speed_proposal.md) and [recorded tests](validation/moveit/bounded_speed/validation.md).

The coupled CAD/manufacturer graph estimate, less the requested 10-unit margins
and rounded down, sets software maxima to 92.14 deg/s and 398.5 deg/s². Both
exceed the old 90/360 floors. Defaults stay 30/180; position calibration,
raw 1000/64 servo profile, startup behavior and shared safety stack are retained.
These are conditional nominal performance estimates, not a physically qualified
safe envelope. See [method and bounds](estimated_operating_limits.md).
No physical motor moved or live hardware process restarted. Step 12 coverage,
physical line quality/speed and the recorded halfway tracking pause remain open.

## November 24: exact tabletop files and live TCP speed

The owner requests horizontal 100 mm circle/square outlines centered on letter
paper, 139.7 mm beyond the front feet, using a 4–18 mm/s drawing-speed band.
Current shared CAD gives a front-foot X of 64.635 mm, hence center X=204.335 mm,
Y=0. The table height is an explicit CAD-underside assumption, not measured.
The pen points down, opposite the plane's upward normal. The owner selected four
straight square sides with separate lifts and chose to retain this exact
placement for a later wrist review. Circle, side and lift files plus an opt-in
collision scene are saved, but current saved-limit full previews have not
passed. No limits, calibration, base height or existing scenes were changed.
See [placement and use](tabletop_paper_examples.md). This remains step-12 work,
not contact qualification or full coverage.

Current and controller-reference TCP speeds are now displayed in mm/s using
the shared model. Real position-only feedback uses a 0.2-second slope window;
stale/missing values remain unavailable. Read-only mock and real-driver/PTY
telemetry checks pass; no physical motors moved. See
[readout contract](cartesian_control.md#live-tcp-speed-readout).

## Latest owner-selected auxiliary grip/startup behavior

Use Grab=1800 µs for one second, then PWM off without opening. Release=1200 µs;
bounds remain 1200–1800 µs. This replaces continuous grip after overheating;
owner reports friction/wedging retains the pen. Saved settings are in
`calibration/grabber.json`; dynamic writing retention remains unqualified.
Grab/Release are available in job, joint-slider and Cartesian testing windows.
Startup capture defaults to ±100° clipped to saved/CAD bounds; joint operation
limits and the existing safety/hold stack are unchanged.

## December 5: force monitoring, pickup operations and complete-run job board

Owner clarified one job means the entire ordered run, containing several strokes,
pickups and gripper actions; the board selects those complete jobs. The new
[implementation guide](force_runtime_and_ordered_jobs.md) records schema 2, atomic
preview, ordered execution, voltage-band configuration, ADC logging and pickup
contact/depth stop behavior. Physical calibration/clearance and actual continuous
force regulation remain open, not silently enabled. Multi-pen return/storage and
inventory remain a follow-up under 13b/16 before unattended pen changes. The HTTPS
import adapter is provisional and read-only until the team supplies the endpoint
contract; no claim/status integration is claimed. No roadmap reliability/physical
acceptance statuses were closed by software sensor or operation tests.

## December 6: website pipeline and V4 roadmap reconciliation

Reviewed source, commits, working tree and recorded mock evidence. The website
now has a Next.js/WebGL drawing studio plus the Flask drawing-job queue/API.
`interfaces/drawing_job/` defines versioned 2D millimetre strokes and the surface
catalog. `pinchy_web_bridge` uploads the local catalog, heartbeats, polls and
validates deliveries, acknowledges them, converts to local job parts, persists
an inbox and returns lifecycle events with retry/deduplication. Its local mock
end-to-end run records website completion. These are implemented software, not
proof of physical drawing or a deployed public HTTPS service.

The job window's **Website drawings** selector loads the next part. Each part
still requires Plan → RViz review → Execute. One drawing is the parent job; parts
are bounded local execution units; stroke and lift are operations inside a part.
The converter may reorder separate strokes by nearest-neighbour travel, without
reversing points within each stroke. It currently adds no automatic pickup,
return/storage or multi-pen switching. Local pickup/grab/release/wait support
remains, gated by installed physical qualification. Website cancellation is not
a remote emergency Stop; started drawings remain under the local operator.

Current setup is `plane_45_deg.slope` only, 5 mm air stand-off, 10 mm lifts,
nominal 6 mm/s strokes. Placement comes from `calibration/drawing_setup.json`
and is unmeasured; the live AprilTag tracker is not feeding this drawing setup.
The V4 hand is the active model; all six positioning joints/limits, base/rack/
camera and table fit are preserved. Jetson plate collision geometry is missing,
and supplier rack clearance at hole 3 is only 2.3 mm. Those remain 13a/19/23 work.

**Contract gaps to resolve:** the website can split source gestures beyond its
80-point stroke cap, and the Jetson converter `_chunks` can split long strokes
for time budgets. It inserts a lift after each resulting piece; shared endpoints
do not preserve uninterrupted marking. Traces shorter than 4 mm use
`enforce_tcp_speed:false`, and generated jobs currently use a fixed speed, not an
explicit min/max range. Before contact qualification, preserve source-stroke
identity, distinguish splitting *between* strokes from splitting *inside* a stroke,
and either solve a complete stroke or reject/report an explicit required split.
Do not infer an owner-approved continuity/speed exception from the existing code.
No motion/planner policy was changed during this documentation reconciliation.

The Vercel/Neon changes remain uncommitted on branch `vercel-postgres`; deployment
is documented as not yet performed. Prior endpoint-contract/website-prototype-only
notes are historical for the local implementation. SVG import remains an open
separate path; using canvas JSON is not implementation of SVG parsing.

## December 7: deferred pickup seating/calibration proposal

Owner asked to save the touch/release/re-touch, grip and small post-grip support
check for later. The [saved sequence](pen_pickup_plan.md#deferred-per-pickup-seating-and-sensor-checks--december-7)
belongs to 13b/13c/13. It is analysis, not implemented automatic probing or an
authorization to move motors. The current priority is diagnosing startup/free-drive
and table teaching after the motor 6 encoder rebase.
