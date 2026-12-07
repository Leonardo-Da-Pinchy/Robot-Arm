> **Superseded December 6, 2026** by the [V4 hand](hand_v4_integration.md). Kept as history.

# Current end effector: December 4 V2, Plate 38 + Key 1

Owner authorized integration December 5, 2026. This supersedes the earlier EE
import deferral for this **specific December 4 bundle**. It does not adopt the
different December 2 `HandOpen_*` export. The December 2 base/rack/camera update
and CAD 4 six-axis positioning chain are retained.

## Source and storage

Archive in `/home/leo/Downloads/`:
`2026-12-04 - Redesigned first hand (V2) - latest models and keys-20261205T034541Z-1-001.zip`.
SHA-256: `57a25432cc06459a2bc065b63b6520d51f5853bc0a9554b196d6772371e8d1cd`.
It contains STL/assembly/reference data, not an updated URDF, frame table or
editable native CAD. Source units are **millimetres**.

All following paths are under `src/pinchy_description/` and installed with it:

| Path | Purpose |
| --- | --- |
| `cad/2026_12_04_hand_v2/source/` | Original assembly STL, individual print STLs, all four key variants and README, preserved by hash. |
| `cad/2026_12_04_hand_v2/provenance.json` | Archive/member mapping, source and derived hashes; owner selection Plate 38 / Key 1. |
| `cad/2026_12_04_hand_v2/registration.json` | Source-to-holder transform, derived Sharpie/contact datums, collision-envelope dimensions and registration evidence. |
| `meshes/2026_12_04_hand_v2/hand_body.stl` | Assembled body/servo/rods/springs/foam/sensor/cartridge in the source rest pose, excluding the assembly's pen and key. |
| `meshes/2026_12_04_hand_v2/key1_snapshot.stl` | Explicit selected Key 1, posed as a nominal CAD snapshot. |
| `meshes/2026_12_04_hand_v2/sharpie_tip_local.stl` | Source assembled standard Sharpie, expressed about its nib datum. |
| `urdf/pinchy_arm.urdf` | Generated shared runtime robot, with the V2 hand replacing the former hand geometry/TCP. |

Plate 38 `Redo_Platform.stl` is the selected platform, not the older platform
included in the Plate 36 sliced file. Key 1 is the three-dot-plus-groove variant;
other keys are reference assets only. Sliced 3MFs remain in the original ZIP.
Earlier dated source/mesh folders remain preserved for history and comparison.

## How registration was established

The archive has no joint-frame transform. Instead of using another EE revision,
the new wrist mounting interface was checked against the existing registered
SO-101 interface. **1,271 vertices on each interface** match bidirectionally,
with maximum residual **0.0000039 mm** after the rigid registration. This is
agreement of CAD geometry, not physical placement accuracy.

The print-frame `Redo_Frame` and the selected Plate 38 platform match their
assembled positions with a **+2 mm Z translation**, to below 0.000001 mm vertex
residual. The assembled wrist axis is therefore at source `(0,0,87)` mm; the
bare exit/contact plane is source Z=0. The assembly is mapped into
`pen_holder_link` by:

```text
XYZ (m): (0, -0.087, 0.0188)
RPY (rad): (-pi/2, +pi/2, 0)

source +X -> holder -Z
source +Y -> holder -X
source +Z -> holder +Y
```

No positioning joint origin, axis, zero, joint order or controller is moved.
No extra arm joint or servo writer is introduced. The current base/rack/camera
frames and saved operating limits are unchanged. The mandatory bounded
**wrist_roll −200°…+200°** override is applied last, after every dated overlay.

## TCP and contact datum

The source assembly's nib end is a 0.5 mm-radius disc; its center defines the
nominal point TCP. The standard Sharpie source mesh's total axial length is
124.5 mm. In `pen_holder_link`, the new nominal uncompressed tip is:

```text
XYZ (mm): (-0.070205962, -166.548362732, 18.779862181)
RPY:      (pi/2, 0, 0)
```

+Z continues pointing out of the nib. `pointer_tip` remains coincident with
`pen_tip`; `tool0` stays at the sixth-axis holder origin. Axial reach changes
from 151 mm to **166.548 mm**, about **15.548 mm longer**. Total origin-to-tip
distance is approximately **167.604 mm**. The small lateral offsets come from
the source assembly's pen geometry, rather than replacing it with the old datum.
At all-zero positioning joints the nominal TCP is approximately
`(0.48318286, -0.00113722, 0.25447694)` m in `base_link`.

The bare-face teaching datum remains **(0,−87,18.8) mm**, normal `(0,−1,0)`.
The existing tool UI can keep that candidate, with operator seating verification
still required. Installed nib seating/compression and actual ink/contact center
remain physically unmeasured; `physical_tip_verified` stays false. A CAD match is
not a physical TCP calibration.

The bundle contains no updated Sharpie Mini datum. `pen_tip_mini` is retained
for compatibility as a **historical analysis-only frame**, explicitly unqualified
for this hand. Do not use it for automatic Mini pickup/drawing until supplied or
measured for the V2 cartridge. Standard Sharpie remains the selected active tool.

## Visual and collision behavior

Runtime body geometry is derived from the actual assembled STL, so print parts
are not mistakenly placed as they lie on a printer bed. Frame/platform matches
are independently checked before derivation. The pen and original assembly key
are removed from the body mesh; the selected Key 1 and nib-local pen are separate
meshes. No surface decimation or geometry tolerance relaxation is applied.

The Key 1 visual is a nominal pose aligned to matching assembled cam contours.
Its hole/identification geometry is taken from the selected Key 1 print, not
assumed identical to the undecorated assembled key. Its CAD angle is **not**
inferred from 1400/1800 µs calibration. Collision represents a **full 360° rotary
cylinder** containing the selected key, with a small mesh margin, so uncertainty
about its actual angle cannot reduce that collision envelope. This is deliberately
more conservative than the design's 56° slot travel; it can reject some paths
that a narrower independently calibrated sweep could permit.

The body uses the assembled **rest snapshot**, not an unmeasured dynamic
compression model. A conservative pen body cylinder is shifted with the new TCP;
its front is 2 mm behind the point nib. No contact exemptions, disabled collision
pairs, joint-limit widening or timing/coverage tolerances were added to make
planning pass. Intended surface contact and spring motion still need separate
qualification. Free twist/whole-stroke planning use the same existing pipeline.

The existing inertias are retained **estimates** because the new STL/README do
not establish assembled measured masses/inertias. Weigh and characterize the
finished hand before treating loaded performance estimates as qualified. The owner subsequently restored the original shared grabber profile on December 5:
Grip 1800 µs for one second then off, Open 1200 µs, 1200–1800 µs envelope
and no pulse slew. This changes the commanded profile, not the V2 geometry. Force-sensor feedback/control is
still a separate planned capability, not activated by displaying its CAD.

## Accepted table profile

The profile's signature covers the complete URDF, so the visual/TCP change needs
an explicit compatibility migration even though table contact kinematics remain.
`tools/migrate_table_for_hand_v2.py` checks:

- Every protected joint, base/camera/rack frame, other geometry, inertia and
  limit is unchanged; only authorized hand/pen geometry and the nib pose differ.
- The old profile validates against the old calibrated description.
- The saved bare-face datum and normal equal the verified new mount/face datum.
- The new profile validates against the new description with the same saved zeros
  and directions. Changed joint origin, physical zero or contact datum rejects.

After these checks, the migration updates the signature and adds audit metadata.
**All ten raw samples, fit, residuals, timestamps, datum and activation remain
unchanged**, including table Z=−5.543838 mm. Backup:
`calibration/table_plane.before-hand-v2-20261205.json.bak`.
This is compatibility maintenance, not re-teaching or independent new accuracy
measurement. Real remounting, changed zeros or different contact-face seating
still require review/re-teaching.

## Build and use

Offline regeneration:

```bash
python3 tools/build_hand_v2_assets.py
python3 tools/build_arm_model.py
colcon build --symlink-install --packages-select pinchy_description
```

No physical controller/model publisher was restarted and no motor/PWM command
was sent during this integration. Use the **next normal controlled startup** to
load the model. Discard previous previews and replan against the new TCP and
collision geometry. Saved world-coordinate examples retain their original
coordinates; their historical feasibility/coverage results are not automatically
qualification of this longer tool.

For inspection without hardware, source the workspace and run:

```bash
ros2 launch pinchy_bringup mock_control.launch.py rviz:=true sliders:=true
```

[Registration, model, collision and full-system validation](validation/hand_v2_2026_12_05/validation.md).
