# Selective assembly import validation — December 4, 2026

The December 2 source archive was inspected and selectively integrated. No
physical motor/PWM was commanded, serial hardware opened by these checks,
camera stream started or running hardware application restarted. Generated
PTY servos and isolated ROS mock domains were used where execution was tested.

## Model and asset evidence

- [Before URDF](model_before.urdf), [model/transform/hash report](model_report.json),
  [source-unit mesh bounds](mesh_bounds_source_units.json).
- Immutable supplied source/mesh hashes in
  `src/pinchy_description/cad/2026_12_02/provenance.json`; native SolidWorks,
  source documents, fixture script and reference images retained there.
- Only base/camera link visual/collision subtrees and nine camera/rack fixed
  joints change. Canonical comparison of every protected element confirms
  unchanged EE, TCP, positioning kinematics, inertias, other joints/limits.
- Current Sharpie tip remains `(0,-0.151,0.0188)` m; new EE meshes are absent
  from the runtime URDF. Bounded wrist-roll ±200° override remains explicit.
- Camera translates `(0,-0.0635,0)` m without a rotation change. Rack mouth
  Y positions are 0.122/0.1982/0.2744 m. Fixture bounds/scale/seating conventions
  match the catalog and source STL vertices.
- `check_urdf` successfully parsed the model. All 58 referenced runtime/catalog
  mesh entries resolve through the installed package. Deterministic rebuild
  produces identical URDF bytes. Five affected packages built successfully.

## Tests

All **53 distinct checks** passed in the final applicable configurations:

| Suite | Passed | What it checks |
| --- | --- | --- |
| `tools/test_arm_model.py` | 7 | Original chain/FK at 107 poses, new camera/rack versus source, retained old tips, mesh units, limits/inertias. |
| `tools/test_assembly_2026_12_02.py` | 5 | Strict selective import, source hashes, deterministic rebuild, fixture bounds, table migration and rejection of changed TCP/zero. |
| `tools/test_table_plane.py` | 8 | Fit/profile/signature math plus complete mock capture/save/activate/reload. Its load_tests selects all eight even when invoked through unittest discovery filtering. |
| `tools/test_wrist_unwrap.py` | 4 | Bounded winding/direction and invalid counter behavior. |
| `tools/test_scene_geometry.py` | 5 | Existing floor, solids, supports, geometry validation. |
| `tools/test_jobs_system.py` | 4 | Full job preview/execute/progress/single-use, later-step rejection, scene/cancel/hold and Qt job-window execution. [Log](jobs.log), [execution](job_execution_report.json). |
| `tools/test_wrist_system.py` | 1 | Native multi-turn real-driver/generated-PTY path at both ±200° endpoints and free-drive relock. [Log](wrist_isolated.log), [report](wide_wrist_report.json). |
| `tools/test_platform_tracking.py` | 10 | Geometry, detector, stale data, ROS TF and both mock application compositions; synthetic perception only. [Log](tracking.log). |
| `tools/test_application_startup.py` | 9 | Shared normal/jobs startup options and optional tracker integration. |

The first wide-wrist fixture setup inherited the real activated table profile
while generating different emulated motor zeros/limits, so it could not become
ready. The offline signature calculation confirms that this emulator profile
cannot match the real table signature; the intended runtime compatibility check
was retained. The repeat used an explicitly isolated absent test table profile
and domain 216, then passed. [Initial log](wrist_initial.log) is preserved;
no production guard, real profile or test assertion was weakened to run it.
The initial failed fixture's MoveIt shutdown also logged a teardown segfault;
that run is not counted as a successful system check.

Useful reproduction commands after sourcing ROS and the workspace:

```bash
python3 tools/test_arm_model.py
python3 tools/test_assembly_2026_12_02.py
QT_QPA_PLATFORM=offscreen python3 tools/test_table_plane.py
QT_QPA_PLATFORM=offscreen python3 tools/test_jobs_system.py
PINCHY_TEST_DOMAIN=216 \
PINCHY_TABLE_PLANE_CONFIG=/tmp/pinchy-assembly-wrist-isolated-table.json \
QT_QPA_PLATFORM=offscreen python3 tools/test_wrist_system.py
python3 tools/test_platform_tracking.py
```

For the last wrist command choose a new nonexistent temporary table pathname;
it must not point at any real or unrelated saved profile.

## Accepted table preserved

[Migration audit](table_migration.json) records a guarded one-time signature
migration from the old complete model to the new one. The helper first verified
old saved signature, protected model identity and saved calibration; tests prove
changed TCP or physical zero rejects migration. Raw ten contacts, datum, fit,
residuals, timestamp and activated state remain identical, at horizontal
**Z=−5.543838 mm**. The old active file is retained at
`calibration/table_plane.before-base-rack-20261204.json.bak`. The new profile
passes the unchanged validator against the reconstructed calibrated new model.
This is model compatibility maintenance, not another physical table calibration.

## Deliberately not claimed

Physical fit, camera angle calibration, rack pickup feasibility, full-range
physical wrist traversal, fixture seating, contact accuracy or general drawing
coverage were not established. The old active AprilTag layout/IDs were not
replaced with the source's two tags. New square-platform tag positions and
object registration remain pending. Historical examples retain their geometry.
A live process still has its previously loaded model; the new model/profile
are for the next normal controlled startup, not an automatic live replacement.
