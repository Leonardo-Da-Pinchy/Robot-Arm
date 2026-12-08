# Pen pickup sequence and calibration plan

> December 7 simplification: normal rack transfers use saved joint poses at
> 60°/s / 180°/s². One move-clear step replaces the separate lift/level steps;
> basic pickup uses one touch, with repeated calibration optional. The highlighted
> next-step workflow remains. See [current workflow](pickup_setup.md) and
> [validation](validation/simple_pen_handling_2026_12_07/validation.md).

> December 7 owner revision: Return releases with the marker tip nominally 30 mm
> above its assigned hole, without seating it. The setup tool now plans/executes
> only the highlighted next step and tracks operator-confirmed held-marker state.
> [Current operator workflow](pickup_setup.md). Earlier full-routine/deferred
> return descriptions below are historical; unattended website integration remains.

> December 7: the owner authorized the setup tool. [Pickup setup](pickup_setup.md)
> now implements bounded repeated seating checks and an optional supported
> post-grip check through the shared gateway. Physical qualification remains
> pending. Earlier deferred/proposed statements below are historical.

> December 5 implementation update: see [force monitoring and ordered complete
> runs](force_runtime_and_ordered_jobs.md). This adds the ROS ADC monitor,
> logging/supervision and ordered pickup/gripper operations. Earlier statements
> below describe the prior implementation; automatic drawing-force motion and
> physical pickup qualification remain pending.

Owner decision: include automatic pen pickup explicitly under roadmap 13b. The
existing 1200 µs release / 1800 µs grip-for-one-second-then-off behavior is already
implemented; automatic arm insertion/extraction and grip retention under drawing
loads remain unqualified. This adds no new physical commands now.

## Holder geometry and teaching

Use the shared `pen_hole_N` mouth and `pen_hole_N_tip` seated-nib TFs as nominal
geometry. TF does not measure the printed holder, actual pen height, grip depth or
installation alignment. First verify the installed geometry. If it matches, no
separate hole-position teaching is needed. Otherwise record per-holder corrected
pose, approach clearance, insertion/grip depth and compatible pen type in a
reviewed calibration profile; do not hide corrections in the active pen TCP.
Physical nib calibration and stored-pen placement are separate quantities.

A terminal calibration/inspection command, similar in presentation to joint-limit
teaching, is the preferred initial interface. No separate ROS window is needed.
If actual joint feedback is needed while ROS is running, consume the shared state;
never open a competing serial writer. The eventual motion sequence remains in the
existing ROS planning/execution gateway even when requested from a terminal.

## Required motion sequence

1. Release the gripper and plan a collision-checked transit to a clear approach
   directly above the selected stored pen, with the holder axis aligned vertically.
2. Descend straight down along that same axis to the verified insertion/grip depth,
   preserving orientation and continuous joint configuration. Do not replace this
   segment with a curved free-space motion that can strike the pen or holder.
3. **Optional future contact stop (roadmap 13c):** during the final straight-down
   insertion, stop and hold when the force sensor at the back of the pen holder
   detects the pen seating against it. Confirm that hold before gripping. This
   feature is deferred and disabled by default; the initial sequence uses the
   verified geometric insertion depth.
4. Grip at 1800 µs for one second, then disable PWM using the existing grabber server.
5. Lift straight up along the insertion axis until pen and holder are clear, then
   permit a general transit to the drawing approach. Verify friction retains the
   pen after PWM is disabled and during drawing loads.

Plan/check the complete approach, descent and extraction before insertion.
The current conservative installed-pen collision model must represent the actual
empty/grasped tool states; eventual necessary grasp-contact allowances must be
narrow, explicit and stage-specific. No broad collision exclusions are authorized.
Stop/recovery and serialization remain in the shared stack.

Existing CAD pickup witnesses were not qualified: an earlier witness exceeded
wrist-flex bounds and upright lift clearance was insufficient. The new wrist-roll
range does not establish clearance or solve every other-joint limitation. Recheck
with the present model and physical holder before executing pickup. Software
preview/PTY tests precede an attended physical test; no automatic pickup is
currently claimed complete.


The optional seating stop needs an installed/calibrated sensor, a validated
contact threshold with noise rejection, and measured sensing-to-stop distance.
Bound insertion travel and speed independently of sensing. Missing/stale/invalid
feedback or reaching the insertion limit without contact must stop/hold and report
failure when force-stop mode is enabled; never silently continue as if seated.
This is pickup seating detection, separate from continuous drawing-force control.
See [the deferred ADS1115 integration](force_sensor_ads1115.md#optional-future-pen-seating-stop).

## Deferred: per-pickup seating and sensor checks — December 7

Owner asked to save this proposal and return later. **Analysis only; no new
sequence is implemented or physically authorized.** Existing basic pickup remains
approach/open/straight insertion/contact-or-depth stop/grip/straight extraction.

Proposed refinement:

1. Record stationary unloaded signal above the holder.
2. Approach slowly to repeatable light contact; record position and voltage.
3. Retract until contact clears; repeat one or two times to compare contact
   height and loading/unloading hysteresis. Always finish from the same direction.
4. Grip at a repeatable minimally loaded seating datum, avoiding an uncertain
   gap behind the pen. Keep the existing 1800 µs/one-second/off grip profile.
5. With verified axial support, do one small post-grip loading/unloading check
   to detect seating shift, binding, load bypass and changed sensor response.
6. Lift clear; record the unloaded gripped baseline and verify consistency.

Use bounded travel, speed, signal and retry count. Two probing cycles and one
post-grip check are the initial proposed scope, not tuned physical parameters.
Moving a freely held pen through air does not supply a known compression load.
The rack/reference must provide a verified reaction path during the loading check.
These checks establish seating, preload and repeatability; Newton calibration
requires known loads. Any effective TCP seating correction must invalidate/replan
the remaining drawing, rather than silently reusing a preview for a different
tool length. Per-pen pickup results should be session data with provenance, not
unreviewed edits to source URDF. Physical pickup remains unqualified.
