# Measured cylinder example and tabletop menu cleanup

- Three affected ROS packages built: [build](measured-cylinder-build.txt).
- 23 geometry, portable-job and offscreen job-panel tests passed:
  [unit/UI tests](measured-cylinder-tests.txt). The new curve is checked at 501
  interpolated locations for 5 mm stand-off and inward normal. Checks also cover
  measured dimensions, rim clearance, unchanged speed/acceleration, matching
  collision-cylinder placement and the circle-only active tabletop file list.
- Installed product launch test passed: [launch test](measured-cylinder-launch-tests.txt),
  [report](job_launch_report.json). It loads the new one-stroke cylinder job,
  tests mock Grab/Release, then plans and executes the existing four-step air
  job to controller completion. It does **not** execute or qualify the new
  cylinder path.

The tabletop square and lifts are removed from active source/installed example
menus. Historical inputs remain in the earlier tabletop validation bundle;
historical square analysis tools and portability tests reference that archive.

No live scene or physical output was changed. A complete IK/collision/timing
preview for the new cylinder placement, measured registration, actual platform
footprint and physical tracking remain necessary. Source hashes are recorded
in [source_sha256.json](source_sha256.json).
