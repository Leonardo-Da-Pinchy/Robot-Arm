# Continuous planar yaw

The owner confirmed the multi-reference position calibration was accurate and
requested tracking rotated placements. The active layout now uses
`orientation_constraint.mode: planar_yaw`. Camera extrinsics, intrinsics, the
fitted tracking height, physical tag geometry and spacing bounds are unchanged.

The same-face pair's planar PnP solutions seed yaw. A joint image fit measures
continuous yaw and horizontal translation at the calibrated height, with bounded
tag separation. Roll/pitch stay level. All detection, depth, reprojection,
spacing, ambiguity and freshness gates remain. Other visible faces are excluded
from each fit. No grid snapping or angle offset is applied to measured yaw.

Synthetic tests cover all four faces at non-quarter-turn angles, wraparound,
noisy rotated slides, tag-spacing errors and missing geometry/detections. The
existing fixed-grid mode remains tested separately. Captured-frame replay
(`replay.json`) reports yaw variation and corner errors using the unchanged
physical references. The earlier 1.664 mm maximum was for fixed yaw; measuring
yaw yields a maximum 3.073 mm corner residual on these saved captures. The
physical angular accuracy is not independently measured. Do not attribute the
fixed-yaw accuracy bound to unconstrained yaw mode.

The live camera TF matched the saved profile before a camera-only tracker reload.
Robot control, shared robot description, rack/table references and wrist limits
were not changed by this update.

After reload, the live platform was rotated to approximately −31.52 degrees.
The tracker selected south-face tags 20/21, ignoring visible tag 19. Over an
8-second check, all 166 status messages were valid, 82 base poses were received,
and 80 marker messages included no deletions. Stationary yaw range was 0.101
degree. See `live.json`. The perception package builds; 31 targeted tests pass.

## Position preservation revision

The owner reported a small position regression after freeing yaw and requested
preserving the earlier position transformation. Camera extrinsics, calibrated
height, intrinsics and tag geometry remain unchanged. Continuous yaw now has
an explicit bounded position prior: try the original nearest-quarter-turn
position solve on the same accepted pair. Retain its translation only if its
pixel RMS differs from the continuous fit by at most the existing ambiguity
gap and translation differs by at most 2 mm. Keep measured yaw and validate the
combined pose's depth, RMS and maximum corner error against unchanged limits.
Otherwise retain the continuous planar solution. No incompatible quarter-turn
pose is forced onto a rotated platform. The reported residuals are recomputed
for the actual combined pose; `position_preserved` reports prior use.

`position_preservation_replay.json` compares translation against the pre-yaw
estimator on all accepted held-out grid frames. This verifies the actual
published origin; measured rotation can still move individual mesh corners
around that origin. It does not establish arbitrary-angle contact accuracy or
remove camera angular noise. Tests also cover a small measured rotation with
the prior active, a rotation that releases the prior, all four faces at larger
angles, and continued missing-tag rejection. The tracker is reloaded alone;
robot control is not restarted. `position_preservation_live.json` records the
post-reload status check.

Revision results: all 172 saved grid-reference frames retain the original
translation to numerical precision (maximum difference below 5e-13 mm), with
measured yaw still enabled and combined reprojection RMS below 1.775 px.
All 33 targeted tests pass and the perception package builds. After reload,
88/90 live status messages were valid; two exceeded the unchanged freshness
limit during concurrent checks. The latest status confirms measured yaw,
position preservation and unchanged tracking height are active.
