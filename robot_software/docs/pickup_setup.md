# Attended pen handling: plan and execute the next step

For hand-taught top/middle/bottom joint snapshots, use the separate
[terminal rack recorder](pickup_teaching.md) (`pickup_teach` after connect.sh).
It can supply the pickup line and branch seeds without commanding any motors;
physical pressure-stop qualification remains separate.

Start the normal physical motion application and complete its guided zeroing.
In another sourced terminal, on the same ROS domain, run:

```bash
ROS_DOMAIN_ID=42 ros2 run pinchy_motion pickup_setup
```

The tool attaches to the existing RViz, motion gateway, controller, force monitor
and grabber server. It does not open a serial/PWM writer or move on opening.
Restart the normal application and this window to load these backend/UI changes;
the assistant does not restart or command the physical robot during development.

## Using the step list

Choose **Pick up marker**, **Return / drop marker**, or **Change marker**. Select
what is actually held: **Empty** or marker **1–3**. Unknown cannot start a routine.
Select a pickup target when relevant. Return always uses the **held marker's own
slot**; the pickup-target selector is hidden for Return.

- **Yellow / NEXT** is the only operation that can be planned/executed.
- **Plan next step** plans that operation from the current held/measured pose.
  It does not plan the rest of the routine or send any motor/servo command.
  The pickup approach additionally checks the full insertion corridor before
  accepting that configuration; it does not execute those later steps.
- **Execute highlighted step** executes that one approved step. On success it
  marks the row green and highlights the next row; it never executes it automatically.
- Confirmation rows record your visual observation, without robot/servo commands.
  Servo rows send only the existing grabber command; voltage-baseline rows only read.
- **Replay this step in RViz** animates the current motion preview only. Servo,
  wait and confirmation steps have no moving arm animation; the horn is not modeled.
- An execution failure stays on the failed row in red. **Stop / hold** preserves
  shared powered hold. Reset and confirm the actual held marker after interruption.
- Settings edits reset the routine/review. Reveal **Show pickup / staging settings**
  to adjust insertion/probe bounds or the staging posture. Reset is not a motion.

Planning does not advance the server cursor or inventory. The server rejects
out-of-order, expired, changed-session/model and replayed steps; selecting a later
row cannot skip execution order. Unavailable future insertion does not block the
initial inventory/lift steps. Drawing strokes retain their complete-stroke planning
and timing contracts; this attended stepper is for pen handling.

## Simple joint transfers

Bulk rack moves now use **60°/s joint speed and 180°/s² joint acceleration caps**,
clipped to the model's own limits. They are smooth joint-space moves between saved
angles. There is no runtime OMPL search, fixed-XY Cartesian lift, or separate
level-in-place operation in the normal sequence.

**Move clear and to rack** first tries the fixed staging joints with a checked
up/inward tip path: it cannot dip below or move radially outward from the initial
tip beyond 1 mm validation tolerance. If that path is unsuitable, it uses one
nearby endpoint approximately **60 mm up / 50 mm toward the base**, then staging.
That fallback has a bounded 0.75 s single-endpoint IK budget; it is not a dense
Cartesian stroke search. All resulting joint interpolation is checked for limits,
rates and collisions. Up/in motion depends on the actual collision scene; it is
not a universal guarantee about an unmodeled object.

Saved approach/drop joint poses are supplied for **all three holders**. Every use
checks their current FK target, direction, calibrated bounds and full transfer
collisions. A changed/missing pose gets only a short bounded endpoint search,
never a long whole-stroke/OMPL fallback. The explicit read-only setup command
`tools/cache_rack_poses.py` can recalculate the cache from a saved current URDF
using MoveIt collision queries. It never sends a motion action or servo command.

Collision validation still takes time with the detailed robot meshes. In the
recorded calibrated-mock test, drop-hover planning took about **3.9 s**, the actual
joint move **6.1 s**, and Release planning **0.27 s**. These are cold preview
measurements, not an instantaneous-planning or physical-speed guarantee. An exact
joint-path check is reused only within the same immutable preview request;
no collision proof is persisted/shared across plans or relaxed by the pose cache.

## Return is an air drop

Return is six explicit rows:

1. Confirm which marker is held.
2. Move clear and to rack staging, joint 5 zero.
3. Move to that marker's own pickup approach pose, including saved XY tuning and raised height; release from the same pose.
4. Release at 1200 µs and pause 0.5 s in the same step.
5. Confirm visually that the marker fell and the gripper is empty.
6. Return to staging using the checked joint line.

The default **modeled marker tip is 30 mm above the hole opening**, adjustable
10–50 mm, measured from `pen_hole_N`, not the seated-nib frame. No seating or
pressing descent is imposed for Return. Drop planning checks current hover
alignment; the subsequent return movement is planned as its own step. A gripper
command does not repeatedly solve or preplan a future arm route.

The marker-fall line is visual guidance, not a commanded vertical arm approach.
The magenta planned-step path shows the actual joint transfer. Hole alignment,
actual TCP, passive wedge release and gravity landing still need attended physical
review. If the pen stays wedged, do not confirm Empty.

## Pickup and change

The default is **one touch, with extra calibration off**. The nine rows are:
confirm inventory; move clear/to rack; checked pickup approach; Open;
Insert until sensor contact; Grip; Extract; confirm retention; return to staging.
Baseline readings are included with Touch/Extract instead of separate rows.
The default insertion stops on contact anywhere along the bounded descent,
at the configured insertion speed (2 mm/s by default). It no longer rejects
contact merely because it happened before a separate final 3 mm probe zone.
Repeated calibration retains that separate slow corridor.

The approach selects/checks an entire straight insertion joint branch, including
its retimed interpolation, before moving above the marker. Descent reuses that
branch rather than launching a new whole-stroke search. Cached joint geometry
is always checked against the current tool, limits and scene; it is not a saved
collision approval. Actual interpolation is still checked at 20 ms even though
the rack-specific controller message uses fewer knots. Drawing timing is unchanged.

The December 7 failure was the simplified **marker collision cylinder** against
the rack, both grouped under `pen_holder_link`/`base_link`. The supplied tapered
Sharpie mesh replaces the full-width nose cylinder, with the conservative rear
envelope retained. Nominal CAD seating offsets of **+1 mm for holders 1/2**, zero
for holder 3, are explicit in `pickup_transit.json` and the RViz insertion label.
They keep the full configured insertion length but shift its start/end together.
Rack TFs are unchanged. These offsets are model-fit candidates, not measured
contact calibration. If contact is absent at the bounded end, Grip is not sent.

Grip remains **1800 µs for one second, then PWM off**. Release remains **1200 µs**.
Only insertion and sensor contact moves retain their slow, separately bounded
speeds. Repeated touches and supported post-grip pressure checks remain available
in settings for calibration; they are not part of the default quick sequence.

Contact-sensitive physical steps retain the existing `calibration/pickup.json`
and pressure-profile qualification requirements, freshness/overload/contact-clear
checks and extraction validation before Grip. A pending qualification produces a
preview with no executable token for that step. No TCP correction or continuous
drawing-force correction is applied. Full nominal 60 mm software regressions
are recorded in [the insertion investigation](validation/rack_insertion_2026_12_07/validation.md);
physical clearance, retention and contact stopping remain unqualified.

The same fast saved-joint transfer is used by staged pickup operations in the
complete-job runner. Full drawing jobs still validate their operation list before
execution; the simplified sequence does not split drawing strokes into waypoints.

**Change marker** returns the held marker before picking up the requested one.
Empty skips Return. The staging movement already completed during Return is not
repeated before pickup. If the requested marker is already held, only inventory
confirmation is needed. Marker identity is operator-confirmed, not inferred from ADC.

## State and saved data

`/pinchy_motion/status.pen_handling` reports inventory, session/cursor, contacts
and baselines. Inventory starts **Unknown** after controller startup. Grip/release
sets it to pending/Unknown until the corresponding visual confirmation succeeds.
Accepted gripper commands outside this flow, or a grabber-server restart, invalidate
inventory/session. The grabber publishes a server ID/command counter; automatic
timed PWM-off is not a new command. Physical hand removal cannot be detected.

`calibration/pickup_transit.json` stores staging joints, 60°/s / 180°/s² transfer
caps, up/in retreat distances, saved per-holder joint poses, staging-height
acceptance. Drop now reuses each holder’s pickup approach; the legacy serialized drop-height field is ignored by attended return. **Save staging settings** updates these planning
settings, not physical qualification. The nominal stage TCP is approximately
(19.835,198.200,294.500) mm in base_link, horizontal and above the middle holder.
Every relevant preview checks bounds and the live scene. Joint lines are never
silently replaced with detours; a straight line can collide between clear endpoints.

The interactive client submits one schema-2 `pen_handling` step through the shared
PlanJob/ExecutePlan gateway. It cannot be mixed into an unattended multi-step job
in that format. Existing complete drawing jobs/basic pickup paths remain available;
website-generated automatic multi-pen execution still needs integration/qualification.

New motion/jobs windows default their joint-speed field to **60°/s**. Absolute
ceilings, saved file speeds and slow insertion/probe settings are unchanged.

See [validation](validation/pen_handling_steps_2026_12_07/validation.md) and
[the broader pickup plan](pen_pickup_plan.md).

## Shared pickup/drop points and reusable rack paths

All three drop targets equal their own canonical pickup approaches, using the
saved orientation, TOP +20 mm and holder-specific XY adjustment. Holder 1's
current world-X offset is −0.5 mm. Return uses the held marker's slot even if a
different next pickup target is selected. There is no independent drop-height
control; the legacy serialized field is ignored for attended return.

The first valid plan computes and caches hover joints plus the full insertion
joint branch. Later staging→hover/drop plans reuse those joints rather than
solving the endpoint again. Attended descent/extraction reuse the cached branch;
force feedback still determines where descent stops. Physical-mode caches are
saved under calibration/pickup_transit.json → rack_joint_poses, so they survive
restarts. Model/tool/zero/limit or teaching changes invalidate their stamps;
changed geometry/clearance also rejects stale paths. Speed changes retime the
branch. Current FK/bounds/collision checks and Stop/force guards remain active,
so caching removes IK work, not all planning work. Plan messages identify cached
joint reuse. No cached verdict makes a plan executable without current checks.

Restart the motion application and reopen pickup_setup to load the shared-target
and caching code. A data-only XY adjustment afterward needs reset/replan only.
