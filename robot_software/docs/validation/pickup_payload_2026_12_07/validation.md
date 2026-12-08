# Removable pen payload validation

## Result and scope

The phantom-pen collision during confirmed-empty attended insertion is fixed.
Native MoveIt/FCL validates the full taught vertical paths for all three holders,
with full/partial reverse paths. Loaded poses from the prior collision report
still reject, and an added obstacle still collides with the bare hand. No rigid
hand/rack/table collision was removed. See native_report.json.

A complete nine-step attended pickup for holder 1 ran through the actual ROS
services/actions, MoveIt scene and joint controller, with mock motors, mock PWM
and synthetic ADC contact 2 mm below approach. It completed confirmation,
transfer, approach, release, insertion/contact hold, grip with PWM off, loaded
extraction, retention confirmation and loaded staging. This is not physical
pickup qualification. See attended_system.json. Holder 3's nominal loaded
approach remains a collision; it is not waived or called a successful pickup.

Unknown/general/noninteractive plans retain the conservative attached pen.
Confirmed-empty requests remove only that object from their local robot-state
diff. Grip/extraction restore loaded checks. Preview proof binds payload mode
and inventory; changed inventory cannot reuse an empty preview. The monitored
scene retains and verifies the complete pen geometry; geometry reuse avoids
rebuilding its mesh in every loaded validity request. Missing/changed payload
geometry blocks planning. Contexts reset on exceptions and do not cross threads.

## Verification

- Payload/migration/proof/context regressions: 10 passed.
- Exact preview/execution reuse: 6 passed.
- Pickup setup/probes/qualification UI: 24 passed.
- Attended handling: 13 passed; rack transfer: 8 passed.
- Rack insertion: 9 passed; rack teaching: 10 passed.
- Vertical pickup geometry/extraction: 3 passed.
- V4 provenance/protected chain/frames/rebuild: 5 passed; arm model: 7 passed.
- Native FCL all-three empty paths, loaded rejection and obstacles: 1 passed.
- Full attended ROS/controller/mock peripheral pickup: 1 passed.
- Ordinary ordered-job ROS regressions (continuous stroke/actions, wait cancel,
  pressure overload and sensor loss): 4 passed.
- pinchy_description, pinchy_motion, pinchy_jobs build passed; diff check passed.

The complete attended test took 290.91 s before attachment reuse and 130.96 s
after, including startup, planning, simulated movement and cleanup. This is an
illustrative shared-machine run, not a controlled benchmark; per-step timings
are in planning_timing_comparison.json. Collision sampling/limits were unchanged.

## Calibration migration and physical state

model_before.urdf and table_plane_before.json / rack_teaching_before.json retain
the prior references. Exact relocation verification compares the two pen shapes
and every remaining model element before re-signing. Table contacts, fit, datum,
activation, nine raw joint captures, taught top-vertical mode, TCP, encoder zeros
and bounds are unchanged. All real profiles have backups. Signature now:
`bf7fef10f39179dcb0e08eea9f17f87b7aff247e1b62177b0d48da3665516aa1`.

The temporary ROS test teaching copy was separately signed for its mock model,
which has no physical encoder-zero params; it never replaced physical captures.
Physical pressure/pickup qualification remains false. No physical motor, torque,
ADC/PWM/firmware command or real application launch was performed. Existing user
applications were not stopped; restart is required to load the changed model.
