# Horizontal measured table and joint limits — 2026-11-29

## Owner dataset

The archived original profile contains ten operator-confirmed bare-face contacts,
including raw joint positions, contact normals and timestamps. Refitting preserves
all of these samples. Per owner instruction, normal is fixed to base +Z and Z is
the arithmetic mean: **−5.5438380995 mm**, rather than the intercept of the tilted
fit. The robot's base transform is unchanged. Original profile and refitted profile
are archived here and an immutable calibration backup is retained.

Horizontal residuals: RMS **3.380621641 mm**, maximum absolute **5.231465911 mm**.
Raw heights range **−10.302429614…−0.312372188 mm**. The original unconstrained
fit had **1.776387729°** tilt, RMS **1.070705677 mm**. We follow the owner's known
parallel-table condition; the scatter is retained and shown, not converted into
fictional flat raw observations. Its cause/true physical accuracy is unestablished.
A visible **6 mm** horizontal acceptance threshold is saved explicitly; the old
free-tilt mode remains available with its **2 mm** default.

The measured mean is **3.143838100 mm lower** than the −2.4 mm datum assumed in
the cylinder examples. This supports the owner's objection to that assumption,
but does not explain the whole earlier trace-height complaint. The generic floor
was separately at −20 mm. No existing raised air-path points or fixtures were
relocated. Nib seating and recorded encoder/model tracking error are independent.

## Scene behavior

The owner's active state is retained, so the horizontal table replaces the example
floor on next matching-model startup. It inherits the floor's 1.2 × 1.2 m footprint
and 40 mm thickness with its top exactly at mean Z. Edges remain unmeasured.
Configured fixtures and root TF remain unchanged. Explicit activation uses the
shared operation lock and clears previews. Profiles without new fields retain
legacy sampled-patch behavior.

Integration testing found that MoveIt rejects REMOVE for an absent object. The
server now queries world object names before including a removal; this covers
fresh startup and repeated activation without repeatedly failing readiness.

## Joint verification

Saved ID 6 `pen_pitch`: zero 1288, direction +1, ticks **1280…2416**, angles
**−0.703125°…+99.140625°**. It remains single-turn; only ID 5 wrist roll uses the
expanded ±200° envelope. Host feedback tolerance is up to ten ticks (~0.879°),
while commanded limits remain strict. The firmware's own wide single-turn range
must not be confused with these host bounds.

A new real-adapter/generated-PTY regression uses those exact saved pen-pitch
bounds. Commands one tick below/above, ±360°, and NaN produce no new goal writes
on **any** axis, retain previous servo goals/torque, and cannot auto-resume after
a later valid request. Endpoint conversion tests verify exact endpoint ticks and
reject wrapping feedback at 0/4095. No production joint-limit logic was changed.

Results:

- Hardware package build passed; **35 C++ tests passed** including new pen-pitch
  bounds, existing wrist seams/±200°/reference loss, free-drive failure recovery,
  thermal and powered-hold checks (`hardware-build.txt`, `hardware-tests.txt`).
- **8 table tests passed**, including six geometry/profile cases, full ROS/UI
  capture/save/load/activation, preserved fixture, repeated activation, old-plan
  rejection and fresh-launch automatic table load (`table-tests.txt`).
- **4 wrist/startup tests passed** (`wrist-startup-tests.txt`).
- **7 shared-model tests passed**, including pen-pitch CAD bounds (`model-tests.txt`).
- **27 calibration tests passed**, including refusing pen-pitch CAD-range expansion
  (`calibration-tests.txt`).
- `git diff --check` passed.

The prior full ROS native-wrist relock test traversed simulated feedback to
−199.95117° and +199.95117°; see the earlier
[wide-wrist results](../wrist_plane_2026_11_29/validation.md). That was a generated
bus test, not physical traversal. Actual owner table poses include varied joint 6
angles but do not qualify its mechanical endpoints.

**No physical movement, torque change or servo firmware write was commanded in
this follow-up.** Software guards cannot certify mechanical clearance, bad zeros,
actual overshoot or wire routing. Physical endpoint/full-range safety remains an
attended verification requirement. Calibration file meanings and limits are
listed in [the inventory](../../calibration_files.md).
