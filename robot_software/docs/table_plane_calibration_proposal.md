# Table-plane teaching and wrist-mount review

Historical design discussion. The on-demand tool is now implemented; see
[the current table-teaching guide](table_plane_calibration.md) and
[the owner-authorized wrist override](wrist_roll_400_degrees.md). Descriptions
below of an unimplemented executable or retained tabs are historical.

## Wrist-roll stop and downward tasks

The owner reports a negative-direction wrist-roll stop even when moved by hand
unpowered. Clarify whether motor 12 V was physically removed, then identify the
actual interference: printed parts, horn, fasteners, wiring or servo mechanism.
The installed arm uses Feetech STS3215-12V servos. Supplier documentation lists
360-degree position control and no mechanical angle limit:
[Waveshare ST3215 documentation](https://docs.waveshare.com/ST3215_Servo).
That specification does not establish the assembled wrist's available travel.
Saved limits and encoder wrapping cannot remove physical interference.

Re-indexing the horn/link or relocating the interfering structure could move
the unavailable sector toward a less important orientation. A complete motor
mount reversal and re-indexing the output link are different geometry changes;
the exact proposal needs its assembly transform and collision geometry.
Do not assume a 180-degree software offset creates additional physical travel.
Any physical remount needs updated geometry/zero/direction/range validation.

Compare candidate mounts offline using complete tabletop strokes, downward
pickup approaches and retracts, and cylinder/quarter-pipe paths. Prefer useful
postures inside limits with margin, rather than at the end of travel. Losing a
local roll sector does not automatically prohibit every globally upward pen
direction; the whole chain determines the pen direction. Conversely, a single
downward IK witness does not establish a continuous vertical pickup/retract.
Existing whole-stroke finite searches do not certify either mount's coverage.

## Proposed ROS capture workflow

Use a separate calibration window/CLI attached to the same ROS control stack.
Open it only through an explicit calibration action when needed; normal motion
and job startup must not show the table-teaching window or require recalibration.
Both applications should reuse a valid saved plane and offer an on-demand review
or recalibration action. The plane-teaching executable remains to be implemented.
It must not introduce another motor writer or send automatic contact moves.
Positioning uses the established shared controls; capture itself is read-only.
Any future hand-guiding/torque mode needs an explicit supported workflow rather
than independently dropping powered hold or opening the serial bus.
The implemented [explicit free-drive mode](free_drive.md) provides the shared
torque-off/relock mechanism for manual positioning; table capture/fitting is a
separate proposed feature.

1. Remove the pen. Define and physically verify a fixed contact-face frame on
   the flat EE face from which the pen protrudes. Use a known point in that
   plane and its face normal, not `pointer_tip`. Account for spring travel or
   use a rigid repeatable contact datum; CAD alone is not a verified datum.
2. Seat the face flush at roughly 6–10 well-spread table locations. Record only
   after explicit operator confirmation and a stationary, fresh-feedback window.
   Three non-collinear points are the minimum; closely clustered or collinear
   samples are inadequate. Use actual encoder joint positions and shared FK,
   never commanded targets. Save timestamp, joint pose and the contact transform.
3. Fit `n·p + d = 0` with unit normal toward the robot's above-table side. Report
   point spread, per-sample residuals, RMS and maximum error; reject degenerate
   samples, excessive motion or inconsistent contacts. Face normals provide a
   consistency check but do not replace independently verifying flush seating.
4. Preview a finite translucent patch, normal arrow and captured points in
   RViz. Initially this is a visualization. Saving/activating a table obstacle
   is explicit and uses measured/confirmed XY extents and a finite solid below
   the fitted surface. A plane fit alone does not locate real table edges.
5. Save a separate `calibration/table_plane.json`: base frame, unit normal,
   offset, contact frame/transform, samples, fit quality, patch extents, model,
   active-tool and arm-calibration hashes, and timestamp. The final schema and
   executable names remain to be implemented. Table height should feed object
   placement and the shared MoveIt scene in both motion and job launch paths.
   Activating a new plane invalidates previews.

Repeat/review calibration when the robot or table moves, contact hardware
changes, or joint zeros/model geometry change. A taught plane does not calibrate
the Sharpie nib, cure encoder-to-physical kinematic errors, solve hard stops or
guarantee drawing accuracy across the workspace. The previous held-pose
10.252 mm encoder/model tracking discrepancy remains an independent issue.
The raised cylinder air loops remain temporary offsets, not table calibration.

This work belongs to roadmap 13 (physical pen/contact/table calibration), with
the mechanical wrist review under 13a, scene/placement use in 14 and physical
verification in 23–24. No saved bounds, motor EEPROM, transforms or live scene
were changed by recording this proposal.
