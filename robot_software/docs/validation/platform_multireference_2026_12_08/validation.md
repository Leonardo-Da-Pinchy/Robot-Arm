# Multi-reference camera and flat-platform calibration

The owner confirmed 100 mm physical cells and moved the platform without
turning it between reference positions. Targets refer to the bottom-right
physical corner and actual gray grid lines, not offsets from the blue workspace
cube boundary. Source detections and intrinsics are retained in the JSON files.

Three noncollinear references (near-right, far-right, near-left) fit one camera
pose, a common platform tracking height and north-face tag separation. RGB
sensor height is held fixed to resolve the absolute camera/surface-height gauge.
No focal-length changes or location-dependent correction table are applied.

| Check | Used in fit | Maximum corner error |
| --- | --- | --- |
| Far-left, 16/17, 48 reliable frames | No | 0.854 mm |
| Middle-left, 18/19, 57 reliable frames | No | 1.095 mm |
| Middle-right, 67 reliable frames | No | 1.664 mm |

The middle-left north tag had corrected bits and was rejected normally; the
valid west pair was used instead. No hamming, margin, reprojection, spacing,
depth or freshness limits were relaxed. See `middle_left_validation.json`.

The fit reduces image RMS from 4.890 to 0.534 px. The saved layout fixes grid
orientation and the fitted common top-center height at 30.6952303 mm; remaining
pose parameters are horizontal translation and bounded tag spacing. This
explicit constraint prevents gradual yaw changes and false height/XY coupling
on flat slides. It does not measure arbitrary physical tilt or height.

The shared camera mount origin alone changes. Factory internal camera geometry,
robot joint limits, raw rack/table measurements, V4 hand and pen payload are
preserved. Saved reference signatures were migrated only after an exact scope
check. Wrist roll remains bounded revolute at ±200 degrees.

These results replay captured live observations against confirmed physical
placements. The saved model and tracker still require a controlled startup
together; the powered robot stack was not restarted. An old cached camera TF
is rejected by the new tracker. The shared RViz orthographic grid preset avoids
floor/platform perspective parallax. Physical pen contact and all face pairs
remain separate qualification work; these checks do not establish contact
accuracy or an exact metrology-grade error bound.

Validation completed: camera workspace fit/replay, camera overlay and optics,
platform geometry, constrained translation, ROS publication/tag-loss behavior,
and shared RViz view tests pass. All four affected ROS packages build. A final
scope check confirms only the camera mount origin differs from the saved prior
model, the RGB pose equals the saved profile, and table/rack signatures validate.
