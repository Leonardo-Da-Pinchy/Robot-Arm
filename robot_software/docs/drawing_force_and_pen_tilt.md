# Drawing pressure feedback and travel-following pen tilt

December 8 implementation: optional trailing-nib tilt is now available as an
editable **Drag tilt** angle in both windows, default 0°. It uses a continuous
arc-length tangent field through whole-stroke IK/timing/collision planning.
See [usage and scope](drag_tilt.md). Historical statements below that tilt is
design-only are superseded for this explicit fixed-angle feature; automatic
force-corrected motor control is now implemented for bounded horizontal tabletop
tests in the shared controller. See [automatic tabletop testing](tabletop_force_testing.md).
The historical proposal below describes broader mechanical/curved-surface work;
its earlier implementation-status statements are superseded by that workflow.

> December 5 implementation update: see [force monitoring and ordered complete
> runs](force_runtime_and_ordered_jobs.md). This adds the ROS ADC monitor,
> logging/supervision and ordered pickup/gripper operations. Earlier statements
> below describe the prior implementation; automatic drawing-force motion and
> physical pickup qualification remain pending.

Analysis/design proposal, December 3, 2026. These are two independent features;
combining them requires a qualified mechanical force path and contact model.
**No production controller, planning policy, tool model or hardware setting was
changed.** The only executable addition is an isolated offline geometry example.

## Recommendation

Proceed in this order: establish an instrumented compliant holder; log pressure
while following existing trajectories; qualify optional small, preplanned tilt;
then implement slow, bounded pressure correction through the shared controller.
Keep pressure regulation and tilt independently selectable. Start tilt comparison
at 0°, 5° and 10°, with 15° as a later experiment rather than an adopted default.
These are proposed test angles, not proven useful or safe operating values.
Do not add more sensors before checking whether one sensor receives the load.

Pressure monitoring is relatively small software work. Dependable automatic
pressure adjustment is a controller integration project, not an ADC checkbox.
Generating a tilt field is inexpensive; finding and verifying a complete robot
trajectory with that field remains the substantial planning task.

## What the existing system does

- `tools/force_sensor.py`: exclusive I2C owner/lock, single-ended A0, single-shot
  ADS1115 conversions at 128 SPS by default, raw voltage and calibrated-force
  interpolation when supplied measured calibration. It is not a ROS sensor or
  a controller. The December 3 manual test verified electrical response, but
  unloaded ~3.41 V versus configured 3.3 V remains unresolved. Do not infer a
  supply voltage or force calibration from that observation.
- `src/pinchy_bringup/config/arm_controllers.yaml`: **50 Hz**, position-command
  JointTrajectoryController, position feedback. `server.py` sends a complete
  checked FollowJointTrajectory goal; it does not adjust pressure during it.
- `src/pinchy_hardware/src/feetech_system.cpp`: one shared writer with joint,
  feedback, thermal and fault/hold protections. These contracts must survive
  any new controller. No direct motor-torque command interface is established.
- `paths.py` and `ik.py`: geometric curves, continuous tool-axis interpolation,
  numerical IK with analytic residual Jacobians, whole-stroke configuration
  selection and timed checks. Tool-axis mode fixes pointing direction while
  retaining axial twist freedom; tilt need not add another equality constraint.
- `pointer_tip`: nominal uncompressed Sharpie tip; up to 6 mm source spring
  travel is a CAD statement, not verified usable travel or a spring calibration.
  Physical contact remains unqualified. The apparent table agreement does not
  calibrate pen compression or force.

## 1. Pressure sensing and real-time correction

### Mechanical measurement comes first

The DF9-16 measures compressive load at its sensing area, not a complete force
vector or pressure in pascals. Its sheet lists multiple load-range variants,
response <1 ms and recovery <15 ms, but no usable per-unit force calibration,
accuracy/creep model or validated control-loop bandwidth. Confirm the installed
variant and calibrate the finished assembly.
[DF9-16 manufacturer sheet](https://www.sensor-test.de/assets/Fairs/2025/ProductNews/PDFs/DF9-16.pdf).

The critical mechanical question is whether writing force reaches the sensor.
Our gripper deliberately wedges the pen with PWM disabled after gripping. If
that rigid clamp passes axial force directly into the holder, a disk touching
the pen's rear can read little even while the nib presses hard. Simply installing
a rear sensor does not make it a force-measuring holder.

Prefer a guided, spring-compliant **cartridge carrying the gripped pen**, with
the cartridge's axial reaction passing through a supported sensing disk/puck.
The pen can remain firmly gripped within that cartridge. Lateral guides carry
side loads while minimizing axial binding; the spring/sensor reaction and other
axial supports must be accounted for, rather than providing unmeasured parallel
load paths. A suitable series reaction layout measures the intended load;
preload, spring weight and orientation-dependent gravity require calibration.
Protect the disk from shear and use a repeatable load spreader within its active
area. Tekscan's analogous resistive-sensor guidance supports these mechanical
principles, but supplies no DF9-16-specific calibration constants.
[Tekscan mechanical guidance](https://www.tekscan.com/resources/datasheets-guides/best-practices-mechanical-integration-flexiforce-sensor).

A pen that slides through the existing clamp is another concept, but conflicts
with its current wedged gripping strategy and risks stick-slip. A load cell in
the holder reaction path is an alternative if the film sensor proves insufficient;
a single-axis load cell still does not independently measure lateral force.

### What to add in software

1. **One sensor acquisition owner:** reuse the ADC logic/lock in a ROS component
   or managed reader. Publish voltage, calibrated axial force if available,
   monotonic sample age, sequence, range/saturation and calibration validity.
   Keep blocking I2C and Python file/log operations out of the controller update.
   Avoid representing unmeasured lateral components as a measured 6D wrench.
2. **Calibration and observation:** resolve the supply discrepancy, bench-test
   known loads in the actual holder, loading/unloading hysteresis, hold drift,
   gravity at representative poses and side-force sensitivity. Add a force/time
   plot and recorded path position, tilt, compression and sensor status. Start
   with logging, then contact/overload supervision using the shared Stop gateway.
3. **Contact state machine:** approach → bounded contact acquisition → drawing
   → unload/lift. Define no-contact, overload, stale/invalid sensor, maximum
   compression and sensor-failure behavior. Never keep advancing toward the
   object indefinitely to seek a missing force signal.
4. **Bounded normal correction:** follow the preplanned tangential stroke while
   adjusting a small normal displacement to regulate a calibrated force band.
   Use deadband, filtering, correction position/velocity/acceleration limits and
   anti-windup. Outward normal `n`: excessive force increases outward offset;
   insufficient force reduces it only inside the qualified travel envelope.
   Gains, force targets, travel and latency limits must be measured, not guessed.
5. **Controller ownership and lifecycle:** integrate correction in one controller
   that ultimately uses the existing hardware adapter. Preserve whole-stroke
   preview, cancellation, actual progress, no replay, free-drive exclusion and
   powered fault holds. Do not publish competing trajectory goals per sample.

An initial scalar admittance law could be
`M*x_ddot + D*x_dot + K*x = F_measured - F_target`, with `x` outward. Alternatively
use a bounded slow velocity correction with anti-windup. These are design options,
not tuned laws. Damped local Jacobian corrections can map small Cartesian offsets
to joint positions; they must remain on the selected branch, with conditioning,
position/velocity/acceleration and collision-envelope checks. Do not run the
multi-start whole-stroke optimizer inside each 20 ms update.

ROS 2 has an admittance controller with sensor/kinematics interfaces. However,
the installed Jazzy JointTrajectoryController inherits `ControllerInterface`,
and its documentation explicitly says it is not chainable. Consequently this
is **not** a drop-in “put admittance after our current JTC” change despite the
admittance guide's generic chaining example. Evaluate a supported reference
adapter/custom combined controller or a deliberately validated controller
upgrade. The stock admittance controller expects force/torque interfaces; a
scalar DF9-16 does not become a full wrench by filling unknown axes with zero.
[Admittance controller](https://control.ros.org/jazzy/doc/ros2_controllers/admittance_controller/doc/userdoc.html),
[Jazzy JTC interfaces/preemption](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html).

MoveIt Servo is another possible bounded Cartesian correction backend with
Jacobian/IK, collision, singularity and joint-limit handling. It is not a force
controller by itself, and introducing it requires exclusive execution ownership
and integration with our preview/progress/timing contracts. Its protective
slowdowns must not silently violate an approved drawing-speed minimum.
[MoveIt Servo](https://moveit.picknik.ai/main/doc/examples/realtime_servo/realtime_servo_tutorial.html).

### Timing, speed and compute implications

The ADS1115 supports 8–860 SPS, single-cycle settling and continuous conversions.
At 128 SPS conversion time is ~7.81 ms; at 250 SPS ~4 ms. The current 10 Hz
recording rate was a diagnostic setting, not a hardware ceiling. Four channels
share one multiplexed converter; adding sensors does not provide four simultaneous
860 SPS streams. Use continuous conversion or conversion-ready handling for a
measured acquisition cadence, with sample-age semantics rather than restamping
cached reads as new.
[TI ADS1115 datasheet](https://www.ti.com/lit/ds/symlink/ads1115.pdf).

A proposed starting acquisition target is 100–200 fresh readings/s using a
suitable ADC setting, feeding the existing 50 Hz command cycle. This is a target
to benchmark, not a rate achieved by the current script. A slow initial force
bandwidth around 1–2 Hz is an experiment, not a stability guarantee. ADC rate,
filter delay, Linux/I2C jitter, serial feedback/writes, servo dynamics and compliant
mechanics jointly determine useful bandwidth. The sensor sheet's fast response
or a 50 Hz update does not establish a 50 Hz force-control bandwidth.

At 18 mm/s a 50 ms delay carries the pen 0.9 mm; 100 ms carries it 1.8 mm.
That is along-path travel, not a prediction of force overshoot. Normal penetration
overshoot depends on approach speed, stiffness and stopping response. Passive
compliance must absorb disturbances faster than the outer loop can correct;
monitoring and powered hold alone may leave a nib pressed against the object.
Any automatic relief requires a qualified clear direction, distance and shared
motion behavior; never drop arm torque as a force response.

Simple filtering/scalar feedback and a small damped matrix solve should cost much
less than current global planning; actual end-to-end deadlines need Jetson load
measurements. Collision checking and a validated correction envelope are the hard
integration work. Do not increase the hardware update rate without profiling it.

The desired tangential surface progress remains the planned stroke speed.
Normal correction adds velocity; it is not automatically inside the existing
full TCP-speed/joint limits. Curved-surface offset motion also changes the local
speed mapping. A future explicit contact policy must define/verify contact-point
surface speed, total tool speed and angular/joint limits together. Budget motion
reserve for correction, reject unsafe correction or stop when exhausted; do not
silently slow below the requested minimum or accept arbitrary off-path motion.
A nominal path alone cannot certify every force-corrected configuration.

**Benefits:** contact-loss/overload visibility; compensation for small registration
and surface errors; potentially steadier lines and less nib overload.
**Costs/limits:** mechanical redesign/calibration, drift and friction uncertainty,
control tuning, bounded geometric deviation, possible oscillation, and a
substantial shared-controller integration/qualification effort. Force feedback
cannot repair bad registration, unreachable normals or every planning failure.

## 2. Pen tilt that follows the stroke

### The proposed geometric rule

The idea makes sense as a **preplanned orientation policy**, rather than choosing
an unrelated tilt at each point during execution. Use the whole stroke to create
a continuous tangent/normal field, then solve the complete robot path as before.
Previous orientation helps maintain continuity; it must not accumulate drift.

Let `n` be the outward surface normal, `t` the unit forward tangent projected
onto the surface tangent plane, and `theta` the tilt from normal. Our tool +Z
points **holder → nib**. For the nib to trail its barrel along the travel direction:

`d = -cos(theta)*n - sin(theta)*t`

For +X travel on a horizontal plane the barrel is ahead of the nib (+X) and above
it; the holder-to-nib vector points down and backward. Visualize both directions
before adopting this convention: “lean the pen back” can otherwise reverse the
sign. The opposite lean can be offered as an explicitly named comparison.

For curves, use analytic derivatives or a centered/lookahead **arc-length**
window, not just the next waypoint (which depends on sampling density). Project
onto the local tangent plane. Smooth the heading and preserve sign/continuous
quaternion representation. Transport the prior frame onto the new normal and
choose the closest admissible axis/twist; avoid reset-prone global Euler angles.
The IK axial twist freedom remains available, except where physical jaw/camera
clearance constrains it. Preview the holder as well as the pen axis.

At starts/ends use the one-sided stroke tangent; set initial orientation during
pen-up approach. At cusps/reversals the tangent can vanish or jump by 180°; no
filter can preserve exact geometry, instantaneous drag alignment and nonzero
speed simultaneously. Use an explicit lift/reorientation or separately approved
corner policy. Closed paths require periodic heading smoothing and a joint/twist
closure check; matching first/last pen axes alone does not prove a continuous
joint solution or acceptable cable winding. Existing sharp-square lifts remain.

### Computation and robot behavior

Computing normals/tangents/tilt is O(N), a few vector operations per point: small
compared with IK and collision checking. Previous orientation adds continuity,
not a large combinatorial search. A **single chosen tilt law** still fixes two
pointing-axis degrees of freedom just like current tool-axis mode. Searching
several angles or lean directions creates additional path candidates and may
materially increase planning time. Do not conflate this with already-authorized
axial twist freedom or implement an implicit normal-cone search.

Tilt can improve one robot configuration and worsen another. A direction-following
tilt rotates as the artwork curves and can consume wrist speed/range or create
holder collisions. For an ideal flat 60 mm circle at 18 mm/s and 15° tilt,
heading turns at 34.38°/s while the **minimum pen-axis** angular speed is 8.90°/s.
Those are not joint speeds; a constrained full tool frame can require more motion,
and robot Jacobian conditioning determines actual joint rates. Small features
and reversals are harder than large smooth curves. Whole-stroke IK/timing,
pen-up approach and full collision verification must run with the selected tilt.

**Potential benefits:** a favorable contact angle, reduced snagging for some
nib/material combinations, and possibly better reachable configurations.
**Potential drawbacks:** lateral nib bending/guide binding, changing line width,
added wrist motion, different holder clearances and contact-point shifts. It is
not established that normal writing is inherently worse for this Sharpie or that
tilting improves accuracy. Compare actual marks at matched force/speed first.

The nominal TCP is a point; a real tilted felt nib contacts a different part of
its rounded/deformable surface. Calibrate effective contact versus angle, force
and wear. Rotation about the nominal TCP preserves the mathematical point,
not automatically the ink center. Consider a simple supported contact-offset
model before claiming geometrically accurate tilted drawing.

## 3. Combining tilt and a rear axial sensor

With no friction or other load path, an axial sensor sees `F_axial = N*cos(theta)`.
At 15° it retains 96.6% of pure normal load; at 20°, 94.0%. Therefore a small tilt
alone should not make the reading disappear. Near-zero response is more likely
load bypass, lost contact, guide binding or an unsuitable sensing arrangement.

For the trailing-nib convention above, assume planar steady sliding, surface
reaction `F = N*n - T*t` and an ideal sensor carrying the full axial reaction.
Its compression is:

`F_axial = N*cos(theta) - T*sin(theta)`

Reversing the lean reverses the friction term. With the **illustrative, unmeasured**
`T/N = 0.3`, a 15° tilt measures 88.8% of N; dividing by cosine alone still
underestimates N by 8.0%. Real holders add preload, moving-part gravity, inertia,
friction/hysteresis and unknown load sharing. One scalar reading cannot separate
normal force, friction and these other components. Contact-dependent calibration
can support an approximate pressure band, not a universal true-normal estimate.

Axial compliance also changes the physical tip sideways when tilted: a 1 mm
axial displacement at 15° contains **0.259 mm tangential** and 0.966 mm normal
motion. Regulating pressure by moving along the pen axis can therefore distort
the drawing. Regulate bounded displacement along the **surface normal**, and
model/measure the cartridge's axial compression and effective contact offset.
A linear spring force-to-deflection model may estimate this initially; hysteresis
or binding can require a displacement measurement or better mechanics.

| Option | What it achieves | Limitation |
| --- | --- | --- |
| One axial DF9-16 + floating cartridge + small tilt | Lowest additional hardware; useful contact/axial-load band | Surface normal force remains approximate; requires real load-path calibration. Recommended first prototype. |
| One-axis load cell in the same reaction path | Alternative if film-sensor repeatability is inadequate | Still one component; does not remove friction-angle ambiguity. |
| Independent axial and tangential sensing | Can separate components in a known motion plane | Curved paths rotate that plane; mechanical coupling/calibration must be identified. |
| Three-axis force sensor/flexure | Resolve force vector and project onto known surface normal | More mechanical/electrical work; six-axis sensing is unnecessary unless moments are also needed. |
| Several disks behind the same axial plate | Load distribution/tilting moment clues | They still do not directly measure tangential force; not a solution by sensor count alone. |

If normal force accuracy later proves inadequate, upgrade the sensing geometry
rather than adding identical rear disks indiscriminately. A separately compliant
stage aligned with the current surface normal can decouple pen angle from force
measurement, but maintaining that alignment on cylinders/quarter pipes requires
more mechanism/control than a fixed rear sensor.

## Implementation and verification sequence

1. **Mechanical/electrical bench:** verify supply, sensor variant, force path,
   spring travel and known-load calibration; include tilt, gravity and side load.
   Request a sectional CAD view showing the proposed sensor/puck/spring/guide and
   where clamp loads go. Choose contact force experimentally; no numeric setpoint
   is established by the current manual press test.
2. **Sensor-only integration:** one ROS reader and live/logged signal; dropout,
   saturation, frozen-data and overload tests. Demonstrate logging while existing
   mock and later authorized physical trajectories retain their timing.
3. **Offline tilt prototype:** circles, S-curves, reverse directions and sharp
   corners on plane/cylinder/quarter pipe; compare whole-stroke feasibility,
   minimum joint reserve, angular limits and planning time. Dry-run physical
   tests require separate authorization. Keep the original normal mode.
4. **Force-control mock/PTY tests:** compliant-surface simulation, delay/jitter,
   contact loss, overload, sensor failure, joint/collision-envelope exhaustion,
   Stop/free drive/recovery and no replay. Verify geometric/speed deviations and
   force response. Benchmark realistic Jetson camera/planning background load.
5. **Supervised physical qualification:** begin with compliant fixture and slow
   approaches; measure force versus independent reference and actual mark error.
   Compare 0/5/10° and forward/reverse strokes before selecting a default. Extend
   to curved objects only after qualified force and contact-point models exist.

Saved example: `examples/analysis/force_tilt/study.py` and `results.json` check the
projection algebra, ideal circle-axis continuity/rate and the numerical examples
above. Run `/usr/bin/python3 examples/analysis/force_tilt/study.py`. This is an
ideal geometry calculation with assertions, not robot IK, contact simulation,
controller stability testing or a hardware qualification.

Roadmap links: pressure acquisition/control in **13c**, contact/tool calibration
in **13**, tilt generation in **14**, continuous-stroke feasibility/timing in
**12**, and measured acceptance in **23–24**. Drawing pressure is now a planned
requirement; the rear-contact pickup stop remains optional and separate. The
production strict-normal policy is unchanged until an explicit implementation
request adopts a reviewed optional tilt/contact policy.
