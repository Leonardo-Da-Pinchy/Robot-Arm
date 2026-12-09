# Terminal teaching for the marker rack

Keep the normal physical `start_motion` application and RViz running. In a
second terminal, from robot_software:

```bash
source ./connect.sh --no-port
pickup_teach
```

The recorder subscribes to the existing robot model, measured `/joint_states`
and motion/pressure status. It has no motor, torque, PWM, I2C or motion-service
writer. It neither unlocks nor relocks the arm. Use the existing free-drive
buttons to support and position the arm, then end free drive when finished.
No extra physical startup or second servo connection is made by the recorder.

## Capture each holder

For each of holders 1–3, use the **empty gripper** around a supported marker,
with the marker aligned through the tool's bore:

1. **Top:** the gripper is fully clear above the marker, aligned for insertion.
2. **Middle:** manually lower partway along that same line, retaining alignment.
3. **Bottom:** the intended end of insertion, with only light sensor contact.
   This is not a mechanical hard stop or an instruction to compress fully.

Hold still about one second and press Enter at each prompt. The tool requires
fresh measured feedback, rejects motion exceeding 0.5° during that window,
checks live joint bounds and refuses capture while execution is active. It
keeps native unwrapped angles; it never folds wrist roll back into ±180°.
Each capture records six joint angles in the shared order, spread/sample count,
timestamp, modeled TCP transform, current motion state and any valid pressure
snapshot. TCP coordinates are model-derived, not independent accuracy measurements.

After the third capture, review travel, middle depth, off-axis error and whether
bottom contact was seen. Choose **y** to save. Another explicit **y** activates
geometrically usable data for planning; otherwise the snapshots remain archived.
`q` cancels the current incomplete holder. Earlier completed holders remain saved.

The file `calibration/rack_teaching.json` is created on the first Save. It retains
other holders and backs up prior versions under `calibration/backups/`. No
measured rack data are installed by the developer tests. Capture one holder with
`pickup_teach --holder 2`; inspect saved data with `pickup_teach --show`.
`--file PATH` writes an archival alternate dataset; normal planning reads only
the canonical calibration file.

## How planning uses the points

Active data are tied to the live model/encoder-zero/limit signature. Changed
references cause a clear stale-teaching error; they do not silently fall back
to nominal rack geometry. A changed teaching file invalidates pending pickup
previews and attended sessions; reset the handling routine and plan again.

Travel, verticality, lateral error and direction-change checks are now teacher
warnings that the owner can explicitly acknowledge. Distinct finite poses,
current model/zero/limit signature and idle fresh feedback remain required.
Review existing captures without moving or recapturing the arm:

```bash
pickup_teach --review-existing
```

Activation makes the saved records the planning source; it does not certify an
executable path. The current straight-insertion planner still rejects more than
2 mm lateral drift or about 2° direction change, and a middle outside the span.
It will not replace a badly misaligned captured endpoint with a guessed line.
Collision, joint limits, speed and physical pressure-stop qualification remain.
Shorter or tilted but internally straight captures can be acknowledged.

The planner uses the top pose and its pen direction to fit one straight line;
the measured bottom sets its axial depth. The middle/bottom joint configurations
seed the continuous IK branch along that line. Small lateral/manual errors are
projected onto the fitted line, not reproduced as a kink. All intermediate and
retimed states still need current collision, geometry, speed and limit checks.
It does not simply send three unchecked joint interpolations.

Restart the normal motion application after installing this software, and
reopen pickup_setup after teaching. Its holder selection loads the taught span
into approach/insertion settings, and RViz labels the taught insertion end.
A taught seat replaces the nominal CAD seat offset; the previous +1 mm nominal
corrections are not added again. Explicitly changing clearance still changes
the requested top distance from that seat, with the full path rechecked.
The holder TFs and drop-hover targets remain unchanged: these three pickup
positions do not independently measure the rack-hole opening for gravity drop.

## What this does not qualify

The terminal tool always saves `hardware_qualified: false`. Geometry teaching
**does not remove the physical pressure-stop execution gate**. Three stationary
snapshots do not establish threshold reliability, overload limits, sensor/filter
latency, braking travel, passive retention or repeated seating performance.
The bottom pressure snapshot is evidence to review, not an automatic force or
Newtons calibration. The existing pressure/pickup qualification files and their
physical checks remain. A future reviewed pickup qualification must bind the
current `rack_teaching_revision` too, so changing taught geometry cannot reuse an
old physical approval. No qualification flags are enabled merely by choosing y.

## Improving a joint zero

Do zero work **before** teaching the rack. Comparing FK of recorded joints to
FK of those same joints cannot reveal an unknown zero error. The rack pose,
marker seating/TCP offset, base registration, backlash and joint zeros can all
produce similar endpoint errors. A physical reference supplies the missing
independent information.

Check a suspect link at its CAD zero **relative to its parent**, using a square,
straightedge or alignment jig rather than the apparent final tip position.
Compare the actual link orientation with the RViz joint angle and repeat the
alignment from both directions. A repeatable angular offset suggests a zero
correction; a direction-dependent difference suggests play/backlash. Earlier
joints have longer lever arms: 0.5° over 400 mm can shift the tip about 3.5 mm.
No joint or correction amount can be identified reliably from the three rack
snapshots alone.

Once the joint is identified, the existing terminal calibration has:

For the owner-requested powered startup/keyboard refinement flow, use
[fine_tuner](fine_tuner.md). The command below remains the original read-only
single-joint workflow; wrist roll has a native-safe path in the fine tuner.

```bash
calibrate --step adjust-zero --id N
```

Replace N with the identified motor ID (1–4 or 6). **Stop other serial-control
programs first, support the arm, and have torque already off**: this is the
existing read-only encoder calibration workflow. It records the manually aligned
reference; it does not drive the joint to zero. Corrections up to 10° retain the
sign and existing physical endpoints, clipping angular travel to CAD limits.
The profile becomes unconfirmed for review. The tracked ±200° wrist-roll motor
5 is deliberately excluded from this single-turn helper; use its dedicated
[wrist procedure](wrist_roll_400_degrees.md).

After a zero change, restart with the corrected reference and review/reteach
rack and table calibration as needed. The recorder rejects its old signature
rather than reinterpreting old joint samples under the new zero.

## December 7 top-reference vertical mode

At the owner's request all three saved records use `planning_mode: top_vertical`.
The saved top joints define XY and pen direction. One nearby IK endpoint places
the tool 20 mm above that pose; transit to that endpoint uses the normal checked
joint-space move (60 degrees/s, 180 degrees/s²). Insertion moves in world −Z,
retaining the top pen direction, then extraction follows the same line back to
the exact approach joints. The original top may be tilted; it is not rotated
to a guessed vertical attitude. Middle/bottom joint poses are not path guides.
Only their measured model-Z difference bounds the descent; raw samples remain.
Default total travel including clearance is 76.383 / 62.634 / 55.450 mm.
Probe backoff, contact-repeatability, preview and whole-job paths use this same
translation axis, independently from the pen's orientation axis.

This explicitly replaces the older requirement to fit all three hand-guided
points onto the top pen axis. It does not change TCP, zeros, saved joint limits,
collision permissions or physical pressure qualification. Restart the normal
application and reopen pickup_setup to load the new mode/defaults.

The vertical IK and full/partial extraction pass geometric/timing tests for all
three holders. Native MoveIt still reports modeled Sharpie/rack collisions.
Shape isolation confirms that the first collisions are the hypothetical pen,
not the rigid hand. The normal collision model has not been modified to hide
these contacts. Empty/loaded collision state and installed TCP/seating must be
resolved, and pressure stopping measured, before physical pickup is ready.
See [evidence](validation/vertical_pickup_2026_12_07/validation.md).

The later [payload correction](pickup_payload.md) resolves the hypothetical-pen
collision during confirmed-empty insertion. All three empty paths now pass
native FCL; loaded clearance and physical pressure qualification remain checked.

## Holder 1 world-X adjustment (direction corrected)

Owner set the world/base_link X correction to −0.5 mm to holder 1's approach
before descending. Its record stores world_xy_offset_m = [−0.0005, 0]. This
shifts approach, vertical insertion and return line together; it is not a
diagonal descent back to the old XY. Height remains 20 mm above saved TOP,
orientation and raw captures remain unchanged. Holders 2 and 3 have zero offset.
The complete joint transfer/corridor is rechecked; offsets reject nonfinite or
out-of-range (beyond ±50 mm per axis) values. Reopen/restart after changing it.

All three attended drop points now equal their corresponding canonical pickup
approach poses, including saved offsets and the 20 mm raised height. Returning a
held marker uses its own holder, independent of the next pickup selection. The
old independent drop-height control is removed from the window. Raw rack TFs,
captures and global TCP are unchanged.

## Five-point teaching of every pen top

Run `ROS_DOMAIN_ID=42 ros2 run pinchy_motion pickup_teach --pen-tops` alongside
the normal motion application. Default holders are 1, 2 and 3. The read-only
recorder never unlocks or drives the arm. With the empty, open gripper, capture
point 1 centered at the upper end of a supported pen; points 2–4 progressively
farther down with the bore aligned; point 5 at the lowest allowed insertion /
light sensor contact. Hold still for one second before each capture.

It stores all five measured joint/pressure snapshots, fits the modeled bare-bore
face positions (holder datum 0,−87,18.8 mm) and reports RMS/max line error, modeled
tilt, direction change and the worst point. Enter a point number to recapture
it; repeat as needed. This tests model consistency, not independent physical
accuracy. Sideways drift or inconsistent descent/direction is flagged for review.

Only explicit Save/Activate replaces that holder, with backups. The first,
central and last samples also populate the compatible top/middle/bottom fields.
Fresh teaching selects top_vertical, sets hover/drop 20 mm above the first
sample and clears old XY tweaks (they are already reflected in the newly taught
physical alignment). The last capture bounds insertion. Force stopping remains
live. Changed teaching invalidates previous previews/sessions/caches; reset and
replan after teaching. Existing points are retained until each holder is saved.

## Powered fine teaching (`fine_teach`)

Hand-moved captures store the **measured** joint angles. Under power the
servos settle away from their command (the controller allows about 1.7 degrees
of residual), so replaying a measured capture lands somewhere else. On
December 8, with the arm holding at a holder 2 hover, command and measurement
differed by up to 1.25 degrees (elbow), which is about 7 mm at the pointer tip.

`fine_teach` (or `ros2 run pinchy_motion fine_teach`) saves the **commanded**
joint angles instead. Workflow, with the normal motion application running:

1. Free-drive near the point, then press **End free drive**.
2. Start `fine_teach`, choose holder 1/2/3 or the table.
3. Select a joint with `1`–`6`. `+`/`-` nudge one step, `[`/`]` nudge three
   steps, and `,`/`.` change the step (0.1, 0.25, 0.5, 1 or 2 degrees). `p`
   shows commanded/measured angles.
4. Holder: two captures with the empty, open gripper, in either order.
   `t` = PEN TIP: pen standing in the rack, bore centered on its top end.
   `h` = HOLE: pen removed, bore lined up with the empty rack hole.
   The two modeled bore points define the pen line. The hover is the tip
   capture moved 3 mm up that line with its orientation unchanged
   (`approach_above_m` 0). Pickup then descends straight down in world Z to the
   hole height; `w` reports the line's tilt and how far that vertical descent
   ends sideways from the captured hole point (warning above 2 mm), shows the
   change from the previous hover, saves, clears the old XY tweak and
   activates. Hover/middle/bottom snapshots are solved from the two captures;
   the raw captures are kept under `fine_teach`. The menu lists when each
   holder was last saved and by which method.
5. Table: `c` captures a contact of the flat holder face, `u` undoes, `f`
   fits, `w` saves. Free-drive between contacts while the tool stays open.
   Activate the saved table from the table window afterwards.

An open pickup setup window notices a changed `rack_teaching.json` within a
second, reloads the selected holder and resets its routine.

Nudges are ordinary small goals to the running `arm_controller` (no second
servo writer), at most 6 degrees at 5 deg/s, only while the motion server is
READY, idle and out of free drive. As with the commissioning joint sliders they
are checked against joint limits only, **not collisions**. Records stay
`hardware_qualified: false`; force stopping and planning checks are unchanged.
The tool was unit tested and checked read-only against the live stack; its
nudges had not been exercised on the mock or real arm when this was written.
