# Current end effector: December 6 V4 hand

On December 6, 2026 the owner asked for the model to be updated with team B2's
**V4 hand** URDF. V4 keeps the first hand's sliding block and key but puts them
in a new, longer frame, printed in PETG on 5 and 6 Dec. It replaces the
[December 4 V2 / Plate 38 / Key 1 hand](hand_v2_integration.md) in
`urdf/pinchy_arm.urdf`. The CAD 4 six-joint chain, the December 2
base/rack/camera and every joint limit are unchanged. The **wrist_roll
−200°…+200°** override is still applied last.

## Source and storage

Archive: `~/Downloads/2026-12-06 - V4 hand in the URDF, and the Jetson plate-…/`
`1 - URDF for ROS 2 (V4 hand)/so101_pen_arm_urdf.zip`,
SHA-256 `be16a0a677b571ed1c1fe6b31fc42ce183e175c543c449fb652a3a44422ba0ee`.

| Path (under `src/pinchy_description/`) | Purpose |
| --- | --- |
| `cad/2026_12_06_hand_v4/` | Supplier URDF, frames-only URDF, `frames.csv`, READMEs, build script and picture, as received. |
| `cad/2026_12_06_hand_v4/provenance.json` | Archive hash, per-file hashes, what was not imported (Jetson plate). |
| `cad/2026_12_06_hand_v4/registration.json` | TCP, Mini, mount, inertial and key envelope. Written by `tools/build_hand_v4_assets.py`. |
| `meshes/2026_12_06_hand_v4/` | The 13 `HandV4_*.stl` meshes and `Sharpie_FinePoint.stl` (mm, scale 0.001). |

The archive's other arm, base, rack and camera meshes are byte-identical to the
ones already installed, so they were not copied again.

## What changed and what was checked

`tools/build_hand_v4_assets.py` refuses the export unless all of these hold:

- Every joint in the export, including fixed frames, is identical to the
  December 2 export: type, parent, child, origin, axis and limits. The
  frames-only file is byte-identical too.
- Every link except `pen_holder_link` is identical to December 2.
- All hand meshes share one mount transform. It equals the V2 wrist-mount
  registration within 1e-7, which is the 1,271-vertex wrist-plate match.

The only things imported are:

| Item | Before (V2) | Now (V4) |
| --- | --- | --- |
| `pen_holder_link` meshes | V2 body + Key 1 | 13 `HandV4_*` meshes, from the supplier URDF |
| `pen_tip` (Sharpie TCP) | (−0.0702, −166.5484, 18.7799) mm | (0, −166.548361, 18.8) mm, a 0.07 mm change |
| `pen_tip_mini` | (0, −136.65, 18.8) mm, historical | (0, −119.756, 18.8) mm, the V4 export's frame |
| `pen_holder_link` inertial | 52.3 g (CAD 4 estimate) | 86.1 g with pen (supplier estimate, not weighed) |

With all joints at 0, `pen_tip` is at (0.48318, −0.00116, 0.25455) m in `base_link`.
`pointer_tip` stays on `pen_tip`. `tool0` stays at the holder origin. The
bare-face datum (0, −87, 18.8) mm with normal (0, −1, 0) is unchanged, because
V4 uses the same wrist plates and seat height.

## Collision

- Each `HandV4_*` part keeps its own mesh collision, except the parts that turn
  with the FS90.
- `HandV4_Cam` (the key), `HandV4_Horn` and `HandV4_Screw` turn with the FS90.
  They are visual only. Their collision is `key_rotary_envelope`, a 360° cylinder
  about the horn screw's axis (radius 20.36 mm), so an unknown key angle cannot
  make the envelope smaller. This is the same policy as V2.
- December 7 correction: `standard_sharpie_body` uses the supplied tapered
  `Sharpie_FinePoint.stl`, with its visual-to-holder transform composed exactly.
  The former full-width nose cylinder falsely hit the rack. A separate
  6.5 mm-radius tail envelope retains the former rear extent (124.5–138 mm
  behind the nib). No pen/hand/base collision pair is disabled.
- Meshes are the CAD rest pose. The block's spring travel (the tip moves back by
  up to 5 mm when pressed) is not modelled.

## Table profile

`tools/migrate_table_for_hand_v4.py` works like the V2 migration. It allows
changes only to the hand's visuals, collisions and inertial, and to the
`pen_tip`/`pen_tip_mini` origins. It requires the same bare contact datum and
the same saved zeros and directions. It then re-signs the profile. The raw
samples, fit and table Z (−5.543838 mm) are unchanged. Backup:
`calibration/table_plane.before-hand-v4-20261206.json.bak`. Before/after
evidence is in `docs/validation/hand_v4_2026_12_06/`.
The December 7 collision-only correction has a separate guarded migration,
`tools/migrate_table_for_pen_collision.py`. It rejects any other model or zero
change and preserves all table measurements; no re-teaching was performed.

## Not in the model / still to verify on the arm

- **Jetson plate**: the supplier has not added it to their URDF, so it is not
  modelled here. The arm can hit it when `shoulder_lift` is about −75° or
  further, or when the elbow and wrist fold the hand back over the robot.
  Calibrate with the plate off.
- At pen hole 3 the V4 rods pass the rack with only **2.3 mm** to spare (5.1 mm
  with the 2 Dec hand).
- Physical nib seating and compression, the Mini tip, and the hand's mass are
  all unmeasured. `physical_tip_verified` stays false.

## Test run, 6 Dec

All 58 files in `tools/` were run one at a time, with the emulated ROS stacks
cleaned up between files. The model tests pass (`test_hand_v4_model` 5,
`test_arm_model` 7, `test_hand_v2_model` 3, `test_assembly_2026_12_02` 5).
Failures, and what they turned out to be:

| Test | Result | Cause |
| --- | --- | --- |
| `test_cartesian`, `test_bounded_speed_system`, `test_jobs_system`: `test_01o_broad_stroke_start_search_previews`, then most later tests | timeout, then "Another planning/execution operation is active" | **Load, not V4.** `test_01o` passes on its own (149 s for it and `test_08`). In the full run the Jetson was also running other work, `test_01o` exceeded its 150 s wait, and the still-running search blocked every later test in that file. |
| `test_free_drive`, `HardwareCartesian` | "Planning stack failed" at start-up | Same load: the emulated hardware stack did not report ready within the test's 50 s. |
| `test_08_cli_plan_then_execute` | "Path has no positional movement" | Fails on its own too. The test plans a position-only Cartesian path to the pose the arm has just reached, so it depends on the IK leaving more than 10 µm of error. See *Open* below. |
| `test_feasibility::test_wrist_bound_never_rejects_fk_generated_reachable_poses` | expected axial tool offset 0.149 m | The expected value was the pre-V2 hand (committed model: tip at −0.151 m). V2 and V4 both give 0.166548 m. **Updated to the V4 value.** |
| `test_motion_feedback` (3) | `SimpleNamespace` has no `check_bounds` | **Not V4.** `server.py` gained `check_bounds` in commit c8c87a2 (Nov 24); the test's fake server was last changed Nov 14. Left as is. |

**Open:** rerun `test_08` with the pre-V4 model
(`docs/validation/hand_v4_2026_12_06/model_before.urdf`) to confirm it is
independent of V4 (see the result below).

## Rebuild

```bash
python3 tools/build_hand_v4_assets.py     # verify export, write registration.json
python3 tools/build_arm_model.py          # regenerate urdf/pinchy_arm.urdf
(cd tools && python3 migrate_table_for_hand_v4.py)   # dry run; --apply if needed
colcon build --symlink-install --packages-select pinchy_description
```

No motor, PWM or controller command was sent. Restart the stack normally to
load the model, and discard old previews: replan against the new geometry.
