# Saved-top vertical pickup investigation

## Implemented

- Three original owner datasets retained byte-equivalent at snapshot level,
  backed up and activated as top_vertical planning sources.
- Top joint pose defines XY/orientation; one nearby IK endpoint 5 mm above it,
  followed by the existing collision-checked 60 degrees/s, 180 degrees/s²
  joint transfer. Bounded descent in world −Z, fixed pen direction, shared
  speed timing and sensor stopping; return to exact approach joints.
- Original top-to-bottom world-Z travel bounds descent. Middle/bottom joints
  no longer bias the IK branch. No live zero or TCP edits.
- Conditional backoff/probes/repeatability, attended steps, complete jobs and
  RViz markers distinguish translation direction from the pen orientation.

## Verification and remaining physical blockers

`test_vertical_pickup.py`: all three geometric continuations, full/partial
extractions, limits, fixed XY/direction, new-obstacle rejection, stale/invalid
metadata and unchanged hardware qualification. This is not a collision-free
physical pickup test.

`test_vertical_rack_system.py`: isolated calibrated mock, native MoveIt/FCL.
Full geometry and retiming pass, but all three paths have collision rejections.
The test explicitly verifies and records those rejections; it does not report
successful pickup. See native_collision_report.json. First contacts occur near
the hole at Z 27.8–29.2 mm between base_link and pen_holder_link.

Private shape-isolation MoveIt processes on isolated domain 229 confirmed:
removing only the two modeled Sharpie collision shapes clears each first-contact
state; keeping only those shapes reproduces it. See shape_isolation.json.
These deliberately incomplete diagnostic models were never installed, sent to
the physical stack or used as an execution approval. Physical gripper collisions
and all production pen collision shapes remain intact.

The model currently carries a nominal pen even while empty. Correct empty/loaded
collision representation and the installed gripping/TCP geometry need resolving;
removing the pen everywhere would conceal loaded extraction hazards. Installed
sensor thresholds and braking distance also remain unqualified. No flags were
fabricated from these software tests, and no physical motion was sent.

Original independent references are owner_captures_before.json and
arm_reference.json. Actual runtime uses calibration/rack_teaching.json, not
these evidence fixtures.

## Final regression/build results

- Vertical pickup geometry/extraction/guards: 3 passed.
- Rack teaching: 10 passed; rack insertion: 9 passed; rack transfer: 8 passed.
- Attended pen handling: 13 passed; pickup setup/probe/qualification UI: 24 passed.
- Native MoveIt collision diagnosis: 1 passed by confirming the documented
  rejections for all three holders, not by executing pickup.
- pinchy_motion and pinchy_jobs colcon build: passed; diff whitespace check passed.

No physical motors or grabber commands were issued; no live applications opened.
