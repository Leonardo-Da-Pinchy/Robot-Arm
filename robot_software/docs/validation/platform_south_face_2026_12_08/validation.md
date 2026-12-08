# South face registered to the confirmed (3,2) body corner

The owner confirmed the platform was stationary at the screenshot's (3,2)
placement with its physical edges parallel to the grid. The latest screenshot
makes the intended visible gray intersection explicit: target base XY is
**(0.300, -0.100) m**, from the RViz grid's zero offset and 100 mm cells.
The blue workspace boundary is at minimum X=0.10463529 m; counting from that
boundary instead adds an erroneous 4.63529 mm X offset. The initial correction
made that reference mistake. `reference_blue_boundary.json` and
`fit_blue_boundary.json` preserve it as superseded evidence.

The observed south face is tags 20/21, so body yaw is -90 degrees and the
corrected top-center target is
(0.35953125, -0.04046875, 0.030695230318482383) m.

Relative to the superseded blue-boundary target, the original live observation
gave about 8.34 mm corner error
and yaw -85.74 degrees in continuous mode. The pre-yaw fixed-grid estimator
also had about 4.0 mm X error relative to that target; preserving that position alone
cannot register this face. Previously used camera references were north
16/17, with independent west-face checks. They do not determine this south
face's datum relative to the physical platform body.

`reference.json` retains decoded corners and stream intrinsics. The offline
`tools/calibrate_platform_face.py` fits one planar face registration and a
shared spacing from 64 reliable frames at the confirmed body pose. The saved
south registration is XY=(-4.341918, +8.130403) mm, yaw=+4.053526 degrees,
spacing=82.685621 mm. This is an empirical installed-face datum, not an
independent measurement that the physical print is mechanically skewed by
that angle. The camera pose and known body target are held fixed.

`face_registration.south` transforms only that pair's local geometry before
pose estimation. Camera/base TF, intrinsics, common tracking height, north,
and west pair geometry, robot description and rack/table measurements
are unchanged by this south datum. The east datum is now registered separately. Original quality/spacing/freshness and ambiguity checks remain.
The pair remains coplanar; there is no output-space position/yaw offset shared
by all observations. Arbitrary planar rotation remains measured.

The initial blue-boundary tracker alone was reloaded. At that numeric reference, the live
7-second check received 70 base poses and 136/136 valid statuses, with no marker
deletions. Mean corner error was (+0.482, -0.096) mm; maximum norm was 0.612 mm.
Mean yaw was -89.783 degrees. See `live_reference.json`. Those metrics
were relative to the erroneous blue-boundary target and do not validate visible
gray-grid alignment. The owner had turned the platform to east tags 22/23 before the next live
check. `diagnostic_east_before_registration.json` records that change; its
hardcoded south-corner metric is invalid, while actual STL bounds are valid.
The corrected south target is verified on the saved capture and real STL in
`tools/test_platform_face.py`; it has not been physically rechecked yet.
The subsequent east registration/live check is documented in
`../platform_east_face_2026_12_08/validation.md`. Neither check is a held-out
placement or independent physical contact qualification. Other physical placements/angles on this face
still require independent validation.

Tests cover exact one-face scope and pair selection, registration recovery,
translated and arbitrarily rotated synthetic poses, real captured corner/yaw,
invalid datums, prior position/rotation behavior and previous camera references.
The 37 targeted tests pass and the perception package builds. Synthetic checks
establish implementation correctness, not physical accuracy across the workspace.
