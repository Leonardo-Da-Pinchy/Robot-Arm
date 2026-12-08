# Approach 20 mm above saved TOP

All three active top_vertical records now set approach_above_m to 0.020 instead
of 0.005. Raw joint captures, pen direction and XY, lower stopping bound, zeros,
TCP, table and qualification flags are unchanged; prior records are backed up.
Total default descent/clearance is 76.383 / 62.634 / 55.450 mm. Geometry rejects
an explicit clearance below the saved span plus 20 mm, including stale 5 mm
window/job values. RViz labels the approach as 20 mm above saved TOP.

Native MoveIt/FCL verifies the shared staging-to-approach joint transfer and full
empty vertical corridor, with full and partial reverse paths, for all three.
Loaded collision rejection and a new bare-tool obstacle are still enforced.
See native_report.json and settings.json. No physical motors moved.

Vertical geometry/stale-settings/marker regressions: 4 passed. Pickup UI: 24
passed. Rack teaching: 10 passed. pinchy_motion/pinchy_jobs build passed.
Physical step 5 remains preview-only because pickup and pressure qualification
are still false. This clearance update is not sensor-stop qualification.

Restart the motion application and reopen pickup_setup to load the updated
code/defaults; old previews/sessions are invalidated by the teaching revision.
