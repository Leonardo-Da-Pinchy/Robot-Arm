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

## December 7: owner pauses pen teaching; feedback must be checked first

**Resume at [pen_teaching_resume.md](pen_teaching_resume.md).** Pen 1's five
captures appeared nearly identical despite owner-confirmed hand-guided movement;
fit had negligible span and was not saved/activated. Pens 2/3 were not newly
captured. Existing calibration, holder-1 −0.5 mm adjustment, TOP+20 mm shared
hover/drop and caches remain. Recorder is no longer running after interruption;
start fresh only after confirming joint feedback follows physical movement.
Exact source of the repeated feedback remains unresolved. Roadmap 4 and 13b
record the investigation/pause; no physical motor/torque/relock command was sent.

## December 7: five-point pen-top teaching and live guided session

Owner requests all three pen tops plus multiple samples farther down each pen.
pickup_teach --pen-tops captures five stationary measured joint/pressure samples,
fits modeled bare-bore positions and reports straightness, modeled lean/direction
change and worst point; any point can be recaptured before Save. Save retains
all five plus compatible top/middle/bottom fields, enables top_vertical with
TOP+20 mm hover/drop, resets old XY tweaks and uses the last capture as the
bounded insertion end. Existing records remain until explicit Save, with backups.
No arm/PWM writers are added; physical accuracy is not inferred from FK fitting.
Unit/outlier and synthetic ROS capture/recapture/activation tests passed.

Historical session start: a read-only recorder was started on domain 42. It
later captured an unusable repeated-pose set for pen 1 and was stopped without
saving. See the newer pause/resume note above; do not try to reuse that PTY.

## December 7: cache taught hover and vertical branch across previews/restarts

Owner asks to reuse stable J5=0 staging↔hover joints and up/down path with live
force stops. rack_path now checks valid model/teaching-stamped memory/disk caches
before attempting taught IK (it previously overwrote the cache candidate every
time). After checking first plan, save hover plus insertion branch to existing
pickup_transit.rack_joint_poses in physical mode. Drop reuses the same approach
cache. Cached branches use fixed joint interpolation/retiming without new IK for
attended descent/extraction; every new plan still checks current FK, bounds and
collision scene. Live contact/overload stops and actual stopped extraction start
remain; model/tool/zeros/limits/teaching changes invalidate cache stamps. No
unqualified physical approval is fabricated. UI reports cached joint reuse.

## December 7: −0.5 mm holder 1 adjustment; drop equals pickup approach

Owner sets holder 1 world_xy_offset_m=[−0.0005,0], backed up, preserving all
captures/other holders. All attended return/drop targets now use the shared
pickup.drop_pose helper: exactly the corresponding holder's canonical pickup
approach, including tuning, height and orientation. Drop uses held-marker slot,
not next pickup target. Rack transfer seeds drop from the same taught joints;
loaded collision checks remain. RViz uses the same helper and the old independent
drop-height control is removed; legacy serialized height retained for compatibility
but ignored by attended return. Restart motion/reopen setup for backend change.

## December 7: holder 1 world-X offset reset to zero

Owner reset holder 1 to world_xy_offset_m=[0,0], replacing +1 mm. Prior
value backed up. Approach +20 mm, raw captures and other holders unchanged.
Reset/replan in pickup_setup; no motion-server restart required.

## December 7: holder 1 fine adjustment +1 mm world X

Owner reduced +1.5 mm to +1 mm: world_xy_offset_m=[0.001,0]. Prior value
backed up. Approach +20 mm, raw captures and other holders unchanged.
Reset/replan in pickup_setup; no motion-server restart required.

## December 7: holder 1 final fine adjustment +1.5 mm world X

Owner reduced +3 mm to +1.5 mm: world_xy_offset_m=[0.0015,0]. This replaces
the prior offset. Approach +20 mm, saved captures and other holders unchanged;
backup retained. Reset/replan in pickup_setup; no motion-server restart needed.

## December 7: holder 1 offset magnitude corrected to +3 mm

Owner corrected +30 mm to +3 mm world/base_link X. Holder 1 now stores
world_xy_offset_m=[0.003,0], replacing the previous offset. Top +20 mm,
orientation, 4 mm/s movement and fixed withdrawal remain unchanged. Other
holders/raw captures unchanged; previous data backed up. Reset/replan in
pickup_setup; the already updated motion server does not need a restart.

## December 7: holder 1 offset corrected to +30 mm world X

Owner corrected the previous negative direction: holder 1 now uses
world_xy_offset_m=[+0.030,0]. It replaces −30 mm, not an additional relative
30 mm increment. Top +20 mm, orientation and vertical descent/withdrawal remain;
other holders/raw captures unchanged and prior data backed up. The already
updated running server reads the file per preview, so only reopen pickup_setup
and reset/replan; old teaching revisions invalidate previews. No physical move.

## December 7: owner-authorized fixed vertical withdrawal ignores pen only

Owner explicitly asks for straight-up fixed extraction ignoring pen collisions.
New ignore_pen_during_vertical_extraction=true in pickup_transit.json selects
vertical_extract context only for attended Extract. It omits only the carried
pen in request-local collision state; rigid arm/hand/table/fixture checks stay.
Following joint/staging moves restore the pen. Exact preview proof binds the
separate mode; execution rechecks policy and retains sensor/overload/Stop.

Extraction uses cached insertion joints in reverse from actual held contact to
exact raised approach joints, without a new IK branch search. Geometry, bounds,
actual retimed samples/speed remain checked. No automatic post-lift no-contact
baseline veto is imposed on this simple step. The owner estimate 2 5/8 inches
(66.675 mm protruding beyond bare face) is recorded as an observation, not a
verified/global TCP update. Config is backed up. No physical moves were sent.

## December 7: holder 1 shifted −30 mm world X; extraction diagnosis

Latest run confirms release and timed Grip both accepted (1200 / 1800 µs),
Grip completed, then step 7 Extract rejected nominal carried-pen collisions with
base_link and calibrated_table_patch. No extraction goal was dispatched.
A held-nib length measurement was requested to investigate the nominal 79.55 mm
protrusion beyond the bare face; no guessed TCP edit or collision waiver.

Owner separately requested holder 1 approach −30 mm world/base_link X.
world_xy_offset_m=[−0.030,0] now shifts the entire top-vertical insertion/return
line, retaining 20 mm above saved TOP and orientation. Other holders unchanged;
raw captures preserved/backed up. Nearby endpoint search permits up to 0.5 rad
from the saved seed for nonzero XY adjustment, with normal bounds/collision
checks throughout the joint transfer and insertion. No physical movement sent.

## December 7: grip is a servo step; normal insertion speed 4 mm/s

Latest physical run's Open executed successfully at the service/driver level.
Grip never dispatched: loaded nominal pen collision with base/table rejected
its preview first. Owner requested working servo actions and twice the descent
speed. Grip now remains a stationary, sensor-guarded servo-only step, with no
extraction preflight; the Extract row restores loaded collision checking. Open
remains the existing 1200 µs release. Grab remains 1800 µs for 1 s then off.
No endpoints/timed hold were changed. New GRABBER_COMMAND/GRABBER_OPERATION
logs record accepted/rejected commands and electrical PWM readback, without
claiming physical position feedback. Read-only live status saw two commands,
last Grab, 1800 µs / PWM off / no error; its source cannot be inferred from
old logs. No physical commands were issued during development.

Normal pickup insertion/extraction default and maximum are now 4 mm/s (was
2 mm/s default, 3 mm/s max); explicit slower values remain. Advanced slow
probe remains 0.5 mm/s. All live sensor/overload, collision/limits and Stop/hold
checks remain. Restart motion and reopen pickup setup to load these changes.

December 8: the insertion/extraction speed was briefly 8 mm/s and is back to
4 mm/s. The normal (single-touch) pickup now backs off until the sensor clears
before gripping. Recorded on the arm that evening: gripping right after
"insert until sensor contact" left the sensor at 2.66 V instead of its 3.41 V
unloaded reading, inside the 2.58-2.98 V drawing band, so automatic pressure
strokes skipped contact seeking and drew in the air.

## December 7: owner authorizes attended pickup without qualification gate

Owner explicitly requests step 5 runnable and chooses attended physical testing.
pen_handling now treats missing physical qualification as an informational note,
not a preview-only/execution veto. No calibration flags were fabricated. Fresh
valid force feedback and overload rejection remain hard at preview/execution;
contact stop, bounded travel/speed, collisions, limits, inventory/order/proof,
physical-confirmation checkbox and Stop/hold remain. Autonomous whole-job pickup
policy is unchanged. Restart the motion application to load the policy change.

## December 7: approach clearance increased to 20 mm for every holder

Owner requested 2 cm above the saved TOP, not the saved top height itself.
All three active top_vertical records now specify approach_above_m=0.020;
raw captures, bottom stopping bound, XY and pen direction are unchanged.
Defaults load the longer total span and extraction returns to that raised
approach. The shared geometry rejects stale lower-clearance settings instead
of silently approaching only 5 mm above TOP. Reopen/restart to load updated
code and window defaults. Physical step 5 is still gated by the existing
unqualified pickup/pressure profiles; this height change does not qualify it.

## December 7: removable payload fixes phantom-pen insertion rejection

The two Sharpie collision shapes now live under shared URDF pinchy_payload
metadata and are installed/checked as a MoveIt attachment. Confirmed-empty
attended steps use request-local removal only; rigid hand/fixtures remain.
Grip/extraction restore loaded geometry. Unknown/general/noninteractive jobs
remain conservatively loaded. No new rack/table permission or extra writer.
Preview proof binds payload mode and inventory; execution rejects changed
inventory and restores the scoped mode. Mode contexts cannot leak between
workers or survive errors. Build/import reapplies payload + ±200° overrides.

Native FCL clears all three full empty vertical paths and full/partial reverse
paths; loaded contact states still reject. Table/rack references were re-signed
only after exact shape-relocation comparison, with backups and unchanged raw
samples/zeros/TCP/bounds. Installed pressure-stop qualification remains false,
and nominal loaded clearance (especially holder 3) is still a separate blocker.
Do not call this full physical pickup qualification. See
[payload workflow](pickup_payload.md) and its validation report.

## December 7: owner chooses saved-top/world-Z pickup

The owner explicitly replaces the three-point fitted line with top_vertical
mode: original top joints define XY/direction, approach is 5 mm higher, the
normal 60 degrees/s / 180 degrees/s² joint transfer reaches it, and insertion /
extraction translate in world Z at fixed pen direction. World-Z span from the
old captures bounds the descent; middle/bottom joints are diagnostic only.
All three real records are active in this mode, with unchanged raw snapshots.
Shared contact/probe/extraction/job/preview code distinguishes the travel axis
from pen direction. No TCP/zero/limit or physical qualification change.

Geometric IK/retiming and full/partial extraction pass all three, but native
MoveIt still rejects modeled pen/rack contacts. Private shape isolation confirms
the first collisions are hypothetical Sharpie shapes, not rigid hand shapes.
No production collision shape or permission was removed. Empty/loaded tool
representation, installed TCP seating and physical pressure-stop qualification
remain blockers, so do not claim physical pickup readiness. See
[results](validation/vertical_pickup_2026_12_07/validation.md).

## December 7: owner-requested saved rack activation and alignment analysis

All three saved top/middle/bottom records are activated with explicit owner
acknowledgement of teacher warnings; raw captures and model signature remain.
The teacher supports --review-existing. Finite/bounds/signature and distinct
sample checks remain hard; straight insertion still rejects >2 mm off-axis
or >about 2 degrees direction change instead of projecting a very different
endpoint. Thus these active records are not yet executable pickup calibration.
Actual modeled lateral errors are 22.01/14.73/13.38 mm. Pressure/pickup hardware
qualification remains false. Offline tool/zero fitting is not identifiable;
no live TCP or zero corrections were applied. See
[analysis](validation/rack_alignment_2026_12_07/analysis.md).

## December 7: joint-speed startup default correction

Motion/jobs widgets were constructed at 60°/s, but early server status advertised
a temporary 30°/s cap before model limits loaded. Applying that cap clamped the
field permanently to 30 even after the real ceiling arrived. Status now declares
joint_limits_available, and both windows defer applying caps until limits exist
(older servers fall back to pose availability). Real lower caps still clamp,
and explicitly chosen/loaded speeds are preserved. Point-set missing-speed and
jobs no-stroke defaults are also 60°/s. No actual joint ceiling was increased.
UI/status-sequence, point-set and jobs tests/build are recorded under
`docs/validation/joint_speed_default_2026_12_07/`. No physical launch or motor
command was issued; reopen the window/application to load the corrected code.

## December 7: owner retains table after fine tuning

The owner explicitly approved retaining the old table plane after actual saved
zero refinements on joints 1–4 (now 2214/1898/2246/2186; 5/6 remain 1748/2311).
The old signature was validated against the original-session fine-tuner backup,
then the table profile was re-signed for current zeros/bounds. Ten contacts,
horizontal Z −5.543838 mm, fit, contact datum and activation remain unchanged.
The profile records owner-accepted reuse with no physical remeasurement; the
old table is backed up. Normal runtime validation remains strict for future
changes. Physical pickup/pressure qualification is unaffected. No motor command
or real application launch was issued. [Validation](validation/table_owner_acceptance_2026_12_07/report.json).

## December 7: powered fine tuner

Owner selected powered keys rather than hand-unlocking joints. New
`tools/fine_tuner.py` / connect.sh `fine_tuner` reuses GuidedStartup, its bus
ownership, capture/ramp and monitoring. After all six saved-zero holds, select
ID 1–6; arrows/a/d/+/- nudge one native encoder tick, g accepts an offset, Enter
captures stable actual feedback and saves the refined zero. Blank at selection
verifies zeros/untwisted wrist and finishes with release. No ROS handoff is made.
The normal startup verification remains unchanged; only this editor defers it
until tuning is complete. No physical motor operation was performed in development.

`calibrate --step adjust-zero` without --id forwards to this powered flow;
the existing --id torque-off/read-only command remains. Original session profile
gets a timestamped backup on first save, per-save backups/history remain, and
external calibration edits reject rather than being overwritten. Ordinary
physical endpoints/signs are retained within CAD limits. Native wrist zero is
refined against its original startup anchor, retaining ±200° unwrapped travel.
All nudges are bounded to saved limits and ±10°, with single-tick commands and
health faults distinct from rejected input. No EEPROM changes. New zeros require
normal startup/reference review before drawings and stale rack/table teaching.
See [controls](fine_tuner.md) and [tests](validation/fine_tuner_2026_12_07/validation.md).

## December 7: terminal rack teaching and zero-reference review

`ros2 run pinchy_motion pickup_teach` (or `pickup_teach` after connect.sh) now
guides measured top/middle/bottom captures for holders 1–3 through the existing
ROS joint/model/pressure topics. It never drives or unlocks motors. It saves
`calibration/rack_teaching.json` only on operator Save, with backups and a live
model/zero/limit signature. No actual rack dataset was created by development.
An explicit activation uses a consistent fitted pickup line and all three joint
guides through the shared planner, with full collision/geometry checks. The
setup window loads the taught depth. It does not recalibrate drop-hole TFs.

Teaching changes invalidate pending pickup previews/sessions, and future
physical qualification must bind that teaching revision. Hardware qualification
stays false: snapshots do not establish pressure-stop distance, safe loading or
retention. Three FK-derived positions also cannot identify an unknown joint
zero; use independent physical alignment first. The existing limited read-only
adjust-zero helper is documented; native ±200° wrist roll remains excluded.
See [workflow and zero guidance](pickup_teaching.md) and
[tests](validation/pickup_teaching_2026_12_07/validation.md).

## December 7 follow-up: rack insertion failure and full-corridor checks

The owner's real run completed staging, rack approach and Open, then rejected
the 60 mm descent at 61.7% (35.26 mm). The link-only error initially looked like
hand/base contact, but isolated native MoveIt shape tests identified the
**simplified full-width Sharpie cylinder against the rack**. Removing that pen
shape only in a private diagnostic cleared all three endpoints. The supplied
tapered pen mesh clears slot 3; slots 1/2 also need an explicit nominal +1 mm
seating offset to avoid penetrating their CAD support. These are model-fit
candidates, not physical contact calibration. The actual rack TFs are unchanged.

`build_arm_model.py` now preserves the supplied tapered pen mesh plus the old
conservative rear extent as a separate tail envelope. All other geometry,
joint transforms, encoder calibration and bounded ±200° wrist-roll override
remain. The guarded collision-only table migration kept every taught contact
and fit. No real motion/PWM command or application restart was issued.

`rack_insertion.py` checks/caches the full insertion joint branch before the
approach is accepted, rechecks geometry/collisions on reuse, and uses the same
branch for descent and fixed-end extraction. Basic pickup is nine steps with
one pressure-stopped insertion, so contact can stop it anywhere along its
bounded descent. Extra repeated seating/probe checks remain optional. Fast
joint transfers remain 60°/s / 180°/s². Rack controller knots are less dense,
but actual JTC interpolation, axial alignment, speed and collision checks keep
the 20 ms cadence; drawing defaults remain unchanged.

An integration test also found a post-stop bookkeeping failure: contact history
reread the sensor after the motion completed and could reject an aged snapshot.
It now records the fresh sensor sample and acknowledged held joints that
actually caused the stop. Live movement freshness/overload checks remain.
See [investigation and tests](validation/rack_insertion_2026_12_07/validation.md).
Physical pickup/pressure qualification flags remain pending.

## December 7: simplified fast joint handling

Owner explicitly replaced the elaborate fixed-XY lift/level/search sequence with
simple fast joint transfers. `rack_transfer.py` uses saved joint endpoints for all
three holders' approach/drop poses; all six were numerically generated once and
read-only collision-checked in both directions to staging. `pickup_transit.json`
stores them with **60°/s / 180°/s²** caps and optional 60 mm up / 50 mm inward
retreat. No physical motion/PWM command was issued. Pose-cache records are not
collision or physical qualification certificates; every runtime transfer checks
current FK, bounds and scene. A missing/changed pose has only a short bounded
endpoint search, no OMPL/whole-stroke retry tree.

Departure is one **Move clear and to rack** step: a suitable up/inward joint
transfer directly to staging, or one nearby retreat endpoint before the fixed
staging joints. No fixed-XY lift or separate level-in-place solve. Return is six
rows, with its brief fall wait combined into Release. Pickup defaults to one
seating touch, extra post-grip calibration off, and baseline reads combined with
Touch/Extract (ten rows). Advanced repeat/calibration options remain. Change does
not repeat staging after returning the old marker. Staged pickups in complete
jobs use the same fast transfer helpers; drawing whole-stroke logic is unchanged.

Joint helpers previously used 10–20% scaling; they now enforce the requested
absolute transfer caps, clipped to model limits. Joint-line interpolation and all
collision samples remain. A previously completed check of the exact same joint
message can be reused **within the current preview request only** (same request,
model, scene and exact trajectory); final model/scene/start checks remain. No
collision verdict is persisted/shared across plans.

Calibrated mock return planning measured ~3.9 s for the checked hover transfer,
6.1 s actual motion, ~0.27 s for Release planning. Detailed collision meshes
still consume time; do not claim zero compute or instant cold planning. Short
contact moves retain their slow qualified speed. Physical force qualification,
full 60 mm insertion and broad drawing coverage remain open.
[Guide](pickup_setup.md), [results](validation/simple_pen_handling_2026_12_07/validation.md).

## December 7: attended next-step handling and air-drop return

Owner replaced the setup tool's whole-routine planning with **Plan next step**
and **Execute highlighted step**. It has Pickup, Return and Change modes; explicit
inventory confirmation; yellow-next/green-done/red-failed rows; separate motion,
servo, sensor-baseline, sensor-stop, wait and observation steps. Preview never
advances the cursor. The server validates session/order/model and consumes one
plan token per execution, so clicking later rows cannot skip phases. Drawing
stroke/complete-job planning remains unchanged. See [operator guide](pickup_setup.md).

Return now uses the held marker's own slot and releases with the modeled tip
**30 mm above the hole opening**, adjustable 10–50 mm. No seating, contact or
vertical insertion is imposed for dropping. After lift/level/J5-zero staging,
it selects a checked hover configuration with a joint-line escape back to staging,
releases, waits, and requires visual Empty confirmation before returning to stage.
Holding marker N and requesting N needs no tool change; Empty skips Return.
Inventory is Unknown at startup and after unconfirmed grip/release. Gripper
status now includes server UUID and accepted-command counter; external commands
or restart invalidate inventory/session, while automatic timed PWM-off does not.
The existing 1800 µs / one-second / off and 1200 µs release policies are unchanged.

The initial zero-joint lift is now planned independently of later rack/insertion
failures. A simulated force run also exposed the older pose-only extraction
resolving to different wrist joints. The attended extraction fixes BOTH actual
start and original approach joint endpoint, projects continuous interior IK,
and checks retimed axial corridor, normal, limits/rates and collisions before
Grip and again for extraction. It does not loosen the endpoint tolerance.

Verified on isolated calibrated mock ROS/MoveIt/controller/ADC/PWM stacks:
zero-joint lift, complete nine-step hover-drop return, out-of-order/stale token
rejection, external repeated release invalidation, and a nineteen-step 10 mm
sensor pickup (two contacts/unload, timed grip/off, post-grip check, exact approach
extraction, visual retention confirmation and J5-zero staging). These are mock
software tests, not actual marker acquisition/drop or full 60 mm rack coverage.
Physical force-sensitive steps retain existing pickup/pressure qualification;
free-space test steps are no longer blocked by an unrelated future probe.
No physical motor, torque, PWM command or real-stack/window launch was issued.
[Evidence](validation/pen_handling_steps_2026_12_07/validation.md).

The interactive request is a standalone schema-2 `pen_handling` operation through
existing PlanJob/ExecutePlan, not a new writer or an unattended website tool change.
Restart normally and reopen pickup_setup to load both backend/UI. Owner requests
commands only; do not open the physical application for them.

## December 7: pickup clearance/staging and endpoint stop correction

Owner approved: lift vertically at fixed XY/current orientation to at least
280 mm above the calibrated horizontal table; level the pen only after clearing;
then take a collision-checked **straight joint line** to a fixed rack staging
posture, joint 5 exactly zero. After the pickup/extraction take a checked joint
line back to the same posture. `calibration/pickup_transit.json` stores the
nominal candidate: degrees [-95.921219,-89.030224,13.585469,78.179478,0,2.737959],
TCP approximately (19.835,198.200,294.500) mm above the middle rack holder.
Live read-only MoveIt validity accepted this endpoint; installed clearance is not
qualified. No physical move, PWM command or actual-stack restart was performed.

The pickup setup window exposes height and staging joints/save, joint 5 locked
zero; newly added job-board pickups include staging. Legacy files without
`use_staging` retain the older basic approach. Complete insertion configuration
selection now precedes approach commitment. The screenshot's stopped-endpoint
failure came from nonzero MoveIt endpoint acceleration; pickup-only pen-up
retiming enforces zero endpoint derivatives, followed by polynomial/collision
validation. Drawing stroke timing is unchanged.

A full calibrated mock run passed lift/staging/approach/release/15 mm air
insertion/grip/extraction/return, ending with joint 5 zero. This is not physical
seating qualification. A subsequent full 60 mm, two-touch/post-grip geometry
study still rejected the descent after bounded alternate-configuration search.
No executable prefix was retained; full rack depth/empty-loaded collision
model/installed alignment remain open under 13b. Physical pickup and pressure
profiles remain unqualified, so the physical confirmation checkbox alone cannot
enable Execute. See [guide](pickup_setup.md) and
[results](validation/pickup_staging_2026_12_07/validation.md).

Only the motion/jobs UI **default joint-speed field** changed 30→60°/s, per owner
clarification. Absolute caps, startup behavior and saved file speeds unchanged.
Whole-job aggregate display/validation allows 12000 points / 300 s so repeated
probes and extraction fit; each dispatched motion retains 3000 points / 120 s.
No sampling/geometry/drawing-speed or state-validation check is skipped.

## December 7: subscriber-only startup false conflict fixed

The pickup setup window subscribes to `/robot_description`. The guided-startup
idle guard treated the existence of that topic (including subscribers alone) as
an active robot publisher and refused before enabling motors. It now checks
actual publisher counts for `/robot_description` and `/joint_states`, retaining
the controller-manager and grabber-server guards. Four isolated ROS graph tests
cover subscriber-only allowance, real publisher rejection, controller-manager
rejection and duplicate-grabber rejection. No physical startup completed or
motors were enabled by the failed attempt. Owner now requests commands only;
assistant-opened helper/mock windows are closed. Start the normal physical motion
launcher first, complete guided zeroing, then attach pickup_setup on domain 42.

## December 7: owner-expanded joints 1–3 to URDF bounds

Owner explicitly requested increasing, never narrowing, software position travel
for servo IDs 1–3. `calibration/arm.json` now uses the unchanged URDF bounds:
shoulder pan ±110°, shoulder lift ±100°, elbow flex ±96.829867°. Raw bounds were
updated consistently (945–3449, 766–3042, 1147–3351). Zeros, directions, speed
ceilings, all other joints and URDF are unchanged. These are owner-authorized
software ranges, not newly measured physical endpoints. Original captured
observations remain intact. The accepted table contacts/fit were preserved by
the guarded limits-only migration. Backup and offline validation are recorded
in [the audit](validation/joints_1_3_urdf_limits_2026_12_07/report.json).
Normal startup loads the new profile; no physical motors were commanded.

## December 7: pickup setup window and retained table after range review

`ros2 run pinchy_motion pickup_setup` attaches to the existing motion stack/RViz.
Opening it only shows the selected holder's axial approach/probe/depth markers.
It plans one ordered pickup operation, with optional repeated seating touches,
unload checks and a supported post-grip check. Conditional branches stay inside
the previewed corridor, use the existing controller/hold, and are collision-checked
before dispatch. Grip remains 1800 µs / one second / PWM off; Release 1200 µs.
No physical pickup was executed. Physical model/contact/probe qualification is
still false. Unqualified physical planning may preview but retains **no executable
token**. See [operator guide](pickup_setup.md) and its validation record.

The owner's new motor-6 range capture was 2290–3432 at unchanged zero 2311
(−1.845703125°…+98.525390625°). The review tool incorrectly counted the historical
pre-rebase zero observation 1288 as a current endpoint. It now derives the
current effective zero without rewriting historical observations; saved raw
minimum corrected to 2290, measured angular bounds unchanged. The accepted ten
contacts and horizontal table Z=−5.543838 mm were preserved by a guarded
limits-only signature migration. Current signature is
`add0521ff545a8253bb9e6f5f9e47cd929c5bf109bf18094e8a0cfcec19ea0ab`.
Future joint-limit tool saves preserve a compatible table only when geometry,
zeros and directions are unchanged. Reference/geometry changes remain protected.
The live scene reloaded the accepted table; no controller restart/motor command.

## December 7: workspace-box rear-base datum

Owner placed the existing 400 mm cube's **near X face** 5 inches (127 mm)
forward of the central printed arm-mount base's rear face. Source Base_SO101_T
rear face is source Z=−16 mm; its registered base X origin is −6.36471 mm, giving
rear X=−22.36471 mm. Camera/rack wing endpoints and the rear electronics plate
are not this reference. `config/workspace.json` now spans X=104.63529–504.63529
mm, centered X=304.63529 mm, with Y=±200 mm and Z=0–400 mm unchanged.
CAD reference metadata is saved with the config; mesh/rounded-RPY residual is
under 0.001 mm. Numerical input bounds, object placement, collision geometry,
URDF and all joint calibration remain unchanged. This box is guidance only.
The current motion server caches workspace at startup; next normal startup
loads the new visual position. No hardware restart/motor command was issued.

## December 7 after reboot: motor 6 downward motion hits saved bounds

The new session's serial device is connected at ttyACM0, with no kernel USB
disconnect after its 01:27 startup. Read-only motion-monitor history records
`FREE_DRIVE_FAULT: Measured ticks outside calibrated bounds` at **01:33:06.947**.
Motor 6 was the only joint near/below a saved boundary; its last published angle
was −1.1426° (encoder 2298), later reaching the measurement allowance boundary
−1.582° (2293). The failing raw sample itself is not published.

The owner-requested +1023 encoder translation preserved the old operating range
−0.703125°…+99.140625°. Thus only eight ticks below the new zero 2311 are valid
commands; feedback has ten additional ticks of tolerance, not extra command
travel. Lower motion can make sample() throw before copying a full valid sweep,
so broadcaster output appears frozen while USB remains connected. The nominal
URDF range is about −3°…+100°, independent of the tighter saved range.

Two End-free-drive attempts refused unstable/unhealthy samples; at **01:33:43.844**
End succeeded and the live session later reported READY near +12° on motor 6.
The recorded failure is a bounds fault, distinct from the previous USB disconnect.
Do not widen saved/CAD limits automatically. Next is read-only physical range
review for motor 6 with its new zero retained; if genuinely needed travel exceeds
the source CAD limits, review the mechanism/model separately.
[Evidence](validation/startup_table_usb_2026_12_07/after_reboot_joint6_bounds.json).
No physical command, calibration edit, hardware rebuild or restart was performed
in this diagnosis. Preserve the accepted table fit through a guarded bounds-only
compatibility update after any owner-measured range change.

## December 7: table retained; active failure is disconnected USB

Owner explicitly asked to keep the unchanged table after the EE/motor-6 reference
rebase. Guarded migration preserved all ten contacts, fit, datum and activation,
updating only compatibility signature/audit metadata after checking the exact
+1023 tick translation and unchanged other calibration/model fields. Backup and
negative validation checks are in [the audit](validation/pen_pitch_rebase_2026_12_07/table_preservation.json).
The old note below requiring table review is superseded by this owner-confirmed
review. Live server loaded the measured table again at Z=−5.544 mm.

The remaining runtime fault is USB/serial: kernel disconnected the arm adapter
at 00:55:28 and reconnected it as ttyACM1 at 00:55:30, while controller 487449
kept fd 27 to `/dev/ttyACM0 (deleted)`. Exactly one hardware control stack was
found, no website bridge/competing writer. Driver/free-drive sources have not
changed since November 29. Earlier stationary-sample relock refusals predate
the disconnect; their per-joint cause is not in the logs. No motor/PWM action
or hardware-stack shutdown/restart was performed. [Diagnosis](validation/startup_table_usb_2026_12_07/validation.md).

Pickup touch/release/re-touch and post-grip calibration proposal is saved for
later in [the pickup plan](pen_pickup_plan.md#deferred-per-pickup-seating-and-sensor-checks--december-7);
that historical deferral is superseded by the setup tool above.

## December 7: motor 6 owner-specified encoder rebase

Owner explicitly set `pen_pitch` (motor 6) CAD zero to encoder **2311** and
requested translating both raw operating endpoints by the same amount. Saved
`calibration/arm.json`: zero **1288 → 2311**, min **1280 → 2303**, max
**2416 → 3439** (**+1023 ticks**). Direction +1, angular range
−0.703125°…+99.140625°, velocity and all other joints/URDF remain unchanged.
This is an owner-supplied reference rebase, not a new hardware capture or measured
physical endpoint qualification. Original measured observations remain intact;
audit entries identify the active effective reference and backup path. Profile
confirmation remains false; the normal guided zero confirmation still applies.
[Validation and backup record](validation/pen_pitch_rebase_2026_12_07/report.json).

Offline startup validation passes, and every old in-range raw tick maps to the
same joint angle after translation. No serial/PWM/motor command or running-stack
restart was performed. Restart normally to load the new calibration.
The saved table data/fit were **not** changed or silently re-signed: the changed
zero invalidates its model signature. Review/reteach the table with this effective
reference before planning; no automatic compatibility migration was authorized
by the encoder/limit edit. Existing table-signature protection is retained.

## December 6: roadmap reconciled to V4 and website pipeline

Current EE is the [V4 model](hand_v4_integration.md); the older V2 checkpoint
below is historical. Its five model-specific tests and check_urdf pass; joint
chain/limits, base/rack/camera and table fit are preserved. Jetson plate collision,
tight installed clearances and physical TCP still need qualification.

The website queue/API, JSON drawing contract, CAD surface mapper and
`pinchy_web_bridge` inbox/lifecycle now have a local mock end-to-end completion
record. [Pipeline](drawing_pipeline.md). Public Vercel/Neon hosting is not deployed;
its latest changes are uncommitted. Drawing placement is a static unverified
setup, not live AprilTag registration. Every part requires local Plan/preview/
Execute. No automatic website pickup or continuous force correction is added.

Roadmap 6/14/16/18a/20–22 now reflect implemented software, while 12/15/16 retain
source-stroke splitting and short-stroke speed-policy gaps for review. See
[reconciliation notes](roadmap_task_notes.md#december-6-website-pipeline-and-v4-roadmap-reconciliation).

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
