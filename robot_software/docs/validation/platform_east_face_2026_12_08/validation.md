# East face and visible gray-grid alignment

The latest screenshot shows the platform at the reported (3,2) placement with
22/23 facing the camera. The gray grid has 100 mm cells and zero offset. Its
intended intersection is base XY=(0.3,-0.1) m. The blue working box minimum
X=0.10463529 is not a gray grid origin; using it added 4.63529 mm to the earlier
south reference. That south reference is now corrected separately.

A live diagnostic after the south update identified east tags 22/23 and
approximately 6.36 mm error in the actual rendered mesh's bottom edge. The
previous correction affected south 20/21 only. This face switch is why checking
one pair alone could not establish the current screenshot's alignment.

A fresh stationary 22/23 capture contains 59 reliable frames. At the reported
same grid-aligned placement its body yaw is 180 degrees and top-center is
(0.35953125,-0.04046875,0.030695230318482383) m. `reference.json` stores decoded
corners, intrinsics and the target. Offline fitting yields a face datum of
XY=(-6.693372,+0.020145) mm, yaw=-0.741459 degrees, spacing=83.155160 mm.
`fit.json` records the result. This is an empirical body datum, not proof of
a particular physical tag mounting defect.

Only east-face local geometry is registered. The camera transform, body size,
tracking height, detection/spacing/reprojection/freshness gates and continuous
yaw are preserved. The south datum is also corrected to the gray-grid target;
north/west and all robot/table/rack records are unchanged.

After a camera-tracker-only reload, the live 7-second check received 67 base
poses, 63 mesh messages and 133/133 valid statuses, without marker deletions.
The actual STL vertices were scaled and transformed with each published marker
pose and the calibrated camera TF; their minimum base X/Y extents were compared
to (0.3,-0.1), not to the blue box boundary. Maximum displayed-edge error was
**0.202 mm**, and maximum nominal corner error **0.387 mm**. Mean body yaw was
-179.835 degrees. See `live_gray_grid.json`.

This verifies the reported current placement. It is not a held-out position,
independent physical metrology or pen contact qualification. The south gray-grid
correction is checked against its saved capture and actual mesh bounds; it has
not been physically rechecked after the owner changed to the east face.

All 37 targeted tests pass. The captured south/east regression checks the real
STL and published-marker construction against the visible gray lines. Nominal
inset/spacing recipe tests remain separate from installed-face registration.
