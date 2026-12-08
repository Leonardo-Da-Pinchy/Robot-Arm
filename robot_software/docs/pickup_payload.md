# Empty and loaded pickup collision states

The standard Sharpie mesh and conservative rear-tail cylinder are removable
collision payload geometry, preserved in the shared generated URDF under
`pinchy_payload`. The rigid V4 hand, rotary key envelope, arm, rack and table
collisions remain in the robot/environment. No rack/table collision permission
is added. The payload's touch links reproduce the former same-link and existing
SRDF-adjacent wrist-roll permissions.

The motion server installs the nominal pen in the shared scene and includes it
in loaded/unknown state-validity and planning requests. Once its complete
geometry is verified in the shared scene, requests reuse that attachment; they
do not rebuild/resend the mesh at every sample. Missing/changed payload geometry
blocks the scene check. General pose
moves and noninteractive whole jobs remain conservative loaded checks. Only
attended pen handling can request a bare tool:

- Confirm inventory as Empty (a separate operator action).
- Transfer, approach, open and insertion use empty-tool requests while inventory
  remains confirmed empty. They remove only the carried-pen object from that
  request, never rigid hand shapes or live scene objects.
- Grip sends only the calibrated servo command with the arm held still; it
  does not plan extraction or reject the servo command for a hypothetical pen
  collision. Post-grip arm checks restore the loaded pen. The owner-authorized fixed
  vertical extraction exception is described below.
- Return/drop keeps the pen until the operator separately confirms it dropped.
  Stop, external gripper commands and uncertain inventory cannot silently leave
  the planner in bare-tool mode.

Each preview records its payload mode and inventory signature. The exact
trajectory-validation digest includes the mode. Execution checks that inventory
has not changed, reinstates the preview's scoped mode and retains the normal
model, scene, start, single-use, session-order, Stop and pressure checks. Contexts
are local to the worker, nest for grip checks and reset even after errors; they
do not change other requests or the monitored scene.

## Loading the change

Close the existing application normally and restart it; do not start a second
control stack. The immutable MoveIt model and already imported server code need
a restart. The existing startup/zero sequence is unchanged. Then open the
attended setup window in a second sourced terminal:

```bash
ros2 run pinchy_motion start_motion
```

```bash
ros2 run pinchy_motion pickup_setup
```

Reset the handling sequence and confirm the actual Empty/held marker. The plan
message states `Collision tool: empty` or `loaded`. Use Plan next step, review
its RViz replay, then Execute highlighted step when available.

## Calibration compatibility and remaining checks

`tools/build_arm_model.py` preserves the payload representation on future CAD
imports, in addition to the mandatory ±200° wrist override. The narrowly checked
`tools/migrate_payload_references.py` verifies the two shapes and every other
model element unchanged before re-signing table/rack references. Backups are
saved; original contact samples, plane fit, raw taught joints, TCP, zeros, limits
and active states are unchanged. It rejects other geometry/zero edits.

`PINCHY_RACK_TEACHING_CONFIG` can select an explicit alternate teaching file;
normal use retains calibration/rack_teaching.json. Tests use a temporary copy
signed for the mock model (which has no physical encoder-zero parameters), not
the actual physical capture file.

Removing the hypothetical pen during insertion does not establish the held
marker's actual seating/TCP or pressure-stop distance. In particular, holder 3's
saved top already collides with the nominal loaded pen model, while the bare
hand clears. Loaded checks intentionally retain that rejection until the
installed pen geometry/pose is independently resolved. Pickup/pressure hardware
qualification flags remain false; a software simulation cannot certify them.
The owner explicitly authorized attended physical execution despite that status:
missing qualification is informational in the step-by-step pickup window, with
the existing physical-confirmation checkbox. Fresh sensor/overload, contact-stop,
collision, joint-limit, session and Stop/hold checks remain enforced. Autonomous
whole-job pickup retains its separate qualification policy.

See [validation](validation/pickup_payload_2026_12_07/validation.md).

## Owner-authorized fixed vertical extraction

The owner explicitly requests ignoring pen collisions while pulling straight
up out of the holder. calibration/pickup_transit.json stores
ignore_pen_during_vertical_extraction=true. Only the attended Extract row gets
the distinct vertical_extract collision context: requests omit just the carried
Sharpie object while preserving every rigid hand/arm/environment check.

The trajectory reuses the preflighted insertion joint branch in reverse from
the actual sensor-held start to the exact raised approach joints. It checks the
same constant XY/pen direction, bounds, retimed spline, speed and current rigid
collision scene; no fresh IK branch search or arbitrary joint-space escape is
allowed. A mismatch rejects instead of inventing another path. No automatic
post-lift no-contact baseline condition is added to this simple movement.
Fresh sensor and overload checks plus Stop/hold remain throughout execution.

The preview digest distinguishes vertical_extract from empty and loaded. Its
policy is rechecked before execution. Scene attachment is never removed globally;
following retention confirmation/staging and ordinary motion restore pen checks.
This is an explicit operation-specific exemption, not a verified tool model.
The owner's estimated protrusion 2 5/8 inches =66.675 mm is saved as an observation;
global nominal TCP remains unchanged pending calibration.
