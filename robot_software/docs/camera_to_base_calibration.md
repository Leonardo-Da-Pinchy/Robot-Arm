# Camera-to-base correction

## Current method: calibrate the camera against the arm (hand-eye)

**Why the grid method was replaced (9 Dec).** Every fit below this section lined
the camera up with a paper grid and assumed where that grid sits relative to the
arm. Nothing ever measured that, so camera and arm could disagree by
centimetres: a 9 Dec pen touch-off of the 45° plane found the platform 25 mm
further out, 18 mm to the side, 24 mm higher and turned 6° compared with the
camera. The camera's platform height was also a fixed tracking datum, not a
measurement.

**Method.** One AprilTag (tag36h11, ID 34) is taped flat to the hand. The arm
moves through about 20 poses around a starting pose, through the motion server
only (plan, then execute). At each pose, the arm's joint readings give the link
pose through the same model the planner uses, and the platform tracker's
`/pinchy_perception/detections` give the tag's corner pixels. A least-squares fit
then finds two things together: the camera pose in `base_link`, and where the tag
sits on the hand. It also tries each wrist link and keeps the one the tag is
rigidly on. No grid, ruler, pen length or touch is involved, so the camera ends
up in the arm's own frame.

```bash
python3 tools/hand_eye_calibration.py check --tag-id 34          # is the tag visible?
python3 tools/hand_eye_calibration.py collect --tag-id 34 --tag-size-mm <measured> --out ~/he.json
python3 tools/hand_eye_calibration.py solve ~/he.json --out ~/he_result.json
python3 tools/hand_eye_calibration.py apply ~/he_result.json     # then restart the stack
python3 tools/hand_eye_calibration.py platform-height --apply    # after the restart
```

- **`collect`** starts from wherever the arm is parked. It refuses to start
  unless the tag is clearly visible there. It moves within ±50 mm and ±20° of
  that pose, and returns to it at the end. Ctrl+C sends the motion server's
  Stop.
- **`solve`** reports the fit error in pixels and a leave-one-out accuracy in
  mm (each pose predicted from a fit without it). It also reports how far the
  result moves the camera's view of the platform. It refuses to bless a fit with
  fewer than 8 poses, under 15° of tag rotation, more than 1.5 px RMS or a 95th
  percentile above 3 mm. A large leave-one-out error that persists usually means
  joint-zero error or a loose tag, not camera error.
- **`apply`** does the following:
  - backs up `calibration/camera_extrinsics.json` and the URDF
  - writes the new `base_from_color_optical` (`method: hand_eye_apriltag`)
  - rebuilds the model with `tools/build_arm_model.py` (only the camera mount
    origin changes)
  - migrates the table and rack references with
    `tools/migrate_camera_references.py`
  - turns off the old platform touch-off offset, which was measured against the
    previous camera pose (still saved)
  - restores everything if a step fails
- **`platform-height`** re-measures the platform top height with the new camera
  and stores it as the tracker's fixed height, replacing the old 30.7 mm datum.
  The tracker keeps level/height constraints for stability, because the camera
  sits about 7 cm above the table and sees the platform almost edge-on.

A pen touch-off after this should show only a few millimetres of offset; if it
shows centimetres again, the arm's joint zeros are the next suspect. Offline
checks: `tools/test_hand_eye_calibration.py` (recovers a camera started 4 cm and
6° wrong to under 2 mm / 0.3°).

### Joint zeros from the same tag (December 10)

The same recordings also fit the arm's joint zeros: `zeros` solves the camera
pose, the tag mount and zero offsets for shoulder_lift, elbow_flex, wrist_flex
and wrist_roll together, and checks the result on poses left out of the fit.
Shoulder pan and pen pitch cannot be separated from the camera pose and the tag
mount this way, so they are not fitted.

```bash
python3 tools/hand_eye_calibration.py collect --tag-id 34 --tag-size-mm 19.05 \
    --steps-deg 15 15 20 25 15 10 --dx -80 60 --dy -60 50 --dz -25 60 --out ~/he_B.json
python3 tools/hand_eye_calibration.py zeros ~/he_A.json ~/he_B.json --out ~/zeros.json
python3 tools/hand_eye_calibration.py apply-zeros ~/zeros.json   # then restart the stack
```

`apply-zeros` shifts the zero ticks in `calibration/arm.json`, moves the taught
rack joint poses and cached pickup joints by the same angles (same physical
poses), installs the camera pose fitted with the zeros and re-signs the table
plane (kept as fitted, by owner choice). After the restart, recompute the rack
vertical spans and run `tools/cache_rack_poses.py --model <live description> --save`.

Applied 10 Dec from 54 poses (a set from the usual start pose plus a low set
near the camera): shoulder_lift +2.29°, elbow_flex −1.41°, wrist_flex +3.43°,
wrist_roll +5.36° (each ±0.2°). Held-out tag error went from 1.43 px median /
3.67 px 95th percentile to 0.79 / 1.55 px. The previous zeros are kept in
`calibration/eyeballed_arm.json`.

Check with `tools/corner_demo.py`, which puts the pen exactly on points with no
probing. `--box` touches the four bottom corners of the 0.4 m working box on the
saved table plane; `--platform-top` touches the platform top 15 mm in from its
rounded edges, placed from the live camera (fitted freely from the tag
detections, so a wrong tracker height does not matter); `--home` lifts the pen
and goes to the zero pose. On 10 Dec the pen touched all four platform-top
corners. The box corners landed 5–20 mm closer to the robot than the taped grid
and the far ones met the table early: that matches the shoulder sagging about
2° below its command when the arm is stretched out, not a zero error.

The grid-fit scripts `tools/calibrate_camera.py` and
`tools/fit_camera_workspace.py` were removed on 9 Dec; the sections below are
kept as history.

## Superseded: multiple physical grid references

The current saved `rigid_camera_pose` profile fits one RGB optical-camera pose
from three noncollinear, owner-confirmed placements on the physical **100 mm**
grid: near-right, far-right and near-left. An independent far-left placement
was excluded from fitting and replayed with a maximum corner error of
**0.854 mm** over 48 reliable frames. A second held-out middle-left placement,
using 18/19, is within **1.095 mm** over 57 frames. The final held-out
middle-right placement is within **1.664 mm** over 67 frames. All six positions
are covered by three fitting references and three held-out checks. Those
results used the earlier exact grid-yaw constraint. Continuous measured yaw
was subsequently enabled; its initial replay had up to 3.073 mm corner error and
about 0.1 degree frame-to-frame yaw range on the same captures. See
[continuous yaw replay](validation/platform_continuous_yaw_2026_12_08/replay.json). These are
camera/grid tracking checks,
not physical pen-contact qualification. See the
[reference dataset](validation/platform_multireference_2026_12_08/dataset.json),
[fit](validation/platform_multireference_2026_12_08/fit.json) and
[held-out validation](validation/platform_multireference_2026_12_08/validation.json).

The fit corrects camera roll, pitch, yaw and horizontal position together,
with a shared tag-pair separation and tracking surface height. Camera sensor
height stays anchored to the existing model; intrinsics and recorded factory
internal RGB/depth transforms stay unchanged. Pixel RMS falls from 4.890 to
0.534 px. A one-position horizontal offset cannot identify these angular
errors across the workspace.

A subsequent bounded position-preservation revision restores the pre-yaw
translation on compatible grid captures while retaining measured yaw; see
[position preservation](validation/platform_continuous_yaw_2026_12_08/validation.md#position-preservation-revision).

The current layout measures continuous in-plane yaw while fixing level
roll/pitch and the fitted platform top-center height (`0.0306952303 m` in base coordinates), fitting horizontal translation, yaw
and bounded pair spacing. Allowing each frame to change height had coupled
small height errors into millimeters of horizontal drift at this shallow
camera angle. This height is a tracking datum, not an independently measured
table/contact height. Arbitrary orientation or nonplanar motion requires
explicitly disabling the corresponding layout constraints.

Only the shared camera mount origin changes in the robot description. The
saved table/rack measurements are preserved; their description signatures are
migrated after verifying that exact scope. The new model and tracker must load
together at the next controlled startup. A tracker using the new profile with
an old cached camera TF rejects the mismatch explicitly. No powered hardware
stack was restarted to refresh geometry.

Platform-tracking startup now selects the shared RViz orthographic grid view;
the saved 3D inspection view remains available. Perspective views introduce
parallax between the elevated platform and floor grid, so screenshots from an
orbit view cannot alone establish a physical offset.

## Previous reference: actual gray grid lines

The owner confirmed the physical placement in the latest image 2/3 screenshots
and asked to align the bottom edge with the horizontal gray line immediately
below it and the right edge with its touching vertical gray line. A fresh,
stationary 16/17 capture gives a bottom-right corner at base XY
`(0.202345798, -0.102283237)` m. The actual RViz grid has 100 mm cells and zero
offset, so these lines are **X=0.2 m and Y=-0.1 m**. They are not offsets from
the blue cube corner, whose X=0.10463529 m is 4.63529 mm past a gray grid line.

The saved horizontal correction is **−2.345798 mm X** (toward the arm) and
**+2.283237 mm Y** (left), preserving camera rotation and height. The updated
camera description loads at the next controlled startup; the powered robot
stack was not restarted for a geometry refresh. Raw table/rack measurements
were preserved and validated. Perspective views can still show parallax from
the platform's height above the grid plane; use a true top-down view to judge
line alignment. See
[gray-grid reference validation](validation/platform_pair_grid_lines_2026_12_08/report.json).

## Previous confirmed (3,2) reference and constrained orientation

After reboot, the owner confirmed that the platform was stationary with its
bottom-right corner at grid (3,2), relative to the same lower-left blue cube
corner. A **fresh** 18-frame 16/17 capture was used; an earlier capture at a
different position was explicitly excluded. The live working-region marker
confirmed the reference bounds. Target base XY is `(0.30463529, -0.1)` m.
The new translation-only fit required base adjustments **−0.212824 mm X** and
**+2.969525 mm Y**, preserving camera rotation and height. The empirical camera
yaw remains +1.854877°. Raw table/rack measurements were preserved and their
signatures validated. The reference is a horizontal grid/bounding-corner
alignment; a perspective camera view can show height-related parallax.

To meet the owner's requirement that sliding the platform must not rotate it
in RViz, the active tag layout now explicitly constrains platform orientation
to the workspace grid at 0/90/180/270° in base coordinates. It fits position
and pair spacing only, still rejecting failed image fits. The chosen rotation
is fixed exactly for accepted translation poses, rather than continually
estimating a slightly different yaw at each distance. This is constrained
tracking, not an independent orientation measurement. Arbitrary-angle motion
requires disabling that constraint and restarting the tracker. The running
stack was not restarted; load both profile/model changes at controlled startup.
See [constrained tracking validation](validation/platform_translation_constraint_2026_12_08/report.json).

## Previous (3,3) grid-reference calibration

The owner supplied a screenshot and clarified that its origin is the blue
working-region corner at the lower left, and that the platform's bottom-right
corner should touch grid (3,3), aligned with the grid. The running RViz grid
has 100 mm cells. From `workspace.json`, that working-region corner is
base XY `(0.10463529, 0.2)` m; screen right is base -Y, up is base +X.
The target is therefore base XY `(0.40463529, -0.1)` m.

Thirty stationary 18/19 observations captured before the platform was turned
to show 22/23 were fitted to this reference. Observed yaw was +0.585123°;
the residual correction is -0.585123°, leaving total empirical yaw +1.854877°
relative to the nominal mount with factory internal optics. Horizontal position
is fitted from that same owner reference, preserving the observed height and
roll/pitch. `calibration/camera_extrinsics.json` now uses `reference_pair` mode.
The previous independent guessed offsets are not accumulated. Raw table/rack
measurements and robot kinematics remain preserved and validated.

The 22/23 failure was separately reproduced: its inferred spacing is about
81.13 mm, versus nominal 90.4875 mm, just beyond the ±10% refinement bound.
The east face now uses recorded `face_pair_spacing_m: {east: 0.08113}` in the
tag layout, preserving the nominal asymmetric midpoint and all quality checks.
The inset measurements remain nominal approximate inputs, not exact centers
after this spacing calibration. Recorded failures now pass below 0.25 px RMS.

The shared model and tracker need controlled restart to load the changes; no
running powered stack was restarted. Calibration is fitted to the owner's
specified reference, not independently validated throughout the workspace.
See [reference and face replay](validation/platform_grid_calibration_2026_12_08/report.json).

## Historical angle-only correction — superseded by grid reference

The owner requested testing the remaining 2.44° clockwise error as an angular
calibration error alone. `calibration/camera_extrinsics.json` now enables
`mode: yaw_only`, applying +2.44° counterclockwise about base +Z through the
RGB optical center. The builder computes that pivot from the current shared
model after factory optics are applied, so it survives CAD/model rebuilds.
There is no fitted 9.525 mm inward adjustment or other independent translation.
The camera-body joint position is adjusted only as required to rotate around
the RGB center rather than the body/depth origin; the RGB center's XYZ is
unchanged to numerical precision. Rays and observed platform positions rotate
about that fixed center. Factory internal optics, table/rack raw measurements,
arm kinematics and limits remain preserved. Physical alignment is not yet
validated; the model loads at the next controlled startup.
See [angle-only verification](validation/camera_yaw_only_2026_12_08/report.json).

## Factory optical calibration

`calibration/camera_optics.json` now supplies the recorded D455's factory
depth-coordinate-to-color-coordinate transform for camera serial
`213522254976`. The SDK coordinate mapping is inverted and composed once with
the depth optical frame to set the RGB optical child pose in the shared URDF.
This replaces ideal 59 mm spacing and perfectly parallel sensor axes; it does
not change the nominal body mounting pose or re-enable empirical adjustments.
The RGB optical change is approximately 0.449° and 0.293 mm relative to the
ideal sensor model. It is separate from camera-to-arm mounting calibration.

Focal length and principal point are already read from the current RGB stream
and retained through rectification. SDK ray/map tests across the image passed;
no evidence supports shifting TF by a focal length. The standalone demo's old
8.6 mm reported-Z subtraction is now disabled. The ROS estimator never used it.

The connected camera serial was checked. A fresh factory profile query was
blocked by the active camera owner, so the existing factory calibration recorded
in the repository was used; the physical alignment is not yet independently
validated. Tracker startup rejects a different camera serial while this optics
profile is enabled. The running stack was not restarted; load the shared model
at the next controlled startup. Table/rack measurements were preserved through
the guarded RGB-optical-origin migration. See
[optics verification](validation/camera_optics_2026_12_08/report.json) and
[RealSense projection/extrinsics documentation](https://dev.realsenseai.com/docs/projection-in-realsense-sdk-2-0/).

## Historical reset before the angle-only test

The owner requested reverting all measurement-based corrections because errors
varied across workspace locations. `calibration/camera_extrinsics.json` is now
**disabled**, with zero corrective yaw and no fitted reference pair. At reset,
all three camera fixed joints matched the model saved before error measurements.
The camera-body pose remains XYZ (-19.78853256, -139.3496428, 59.1) mm,
nominal yaw +40°; the subsequent factory-optics change above affects only the
RGB optical child origin.
Prior estimates are backed up, not active. Table/rack raw measurements are
preserved and their references validated. The running ROS stack was not
restarted; the reset loads at the next controlled startup.
See [reset verification](validation/camera_reset_2026_12_08/report.json).

## Historical correction attempts — reverted

The owner reports that a stationary platform appears approximately 9.525 mm
farther from the robot base and 2.44 degrees clockwise in RViz, viewed from
above. These are rough physical observations, not a validated calibration.
The yaw correction is positive 2.44 degrees about base +Z. A reference location
is needed to anchor the translation; the tracker can supply it automatically.

`calibration/camera_extrinsics.json` is the separate, authoritative calibration
overlay on top of the nominal camera TF. The original CAD transforms remain
unchanged. The saved estimate is **enabled for model builds**, using the owner's
rough yaw/distance error and a stationary 15-frame physical tracker capture.
The reported center was (402.8313, -7.3543, 25.7259) mm in `base_link`.
The inferred target is 9.525 mm horizontally toward the base-frame origin,
with unchanged height. `actual_center_m` is therefore an inferred target in
this mode, not an independently measured position. Physical validation remains
pending. The running powered stack was not restarted to load this change.

The owner then reported a remaining 6.35 mm camera-right and 3.175 mm
away-from-camera error after loading that correction. A translation refinement
of RGB optical `(-6.35, 0, -3.175)` mm is now included, preserving yaw and
height. The running camera mount was checked against the prior saved model
before fitting this residual. The profile's `translation_refinements` records
the optical/base offsets; `actual_center_m` includes the refinement.
See [refinement validation](validation/camera_translation_refinement_2026_12_08/report.json).

A subsequent owner observation, viewed from above behind the robot facing into
the workspace, reported 3.175 mm too far right and 3.175 mm too close to the
arm. With the preceding correction confirmed loaded, an additional base-frame
translation `(3.175, 3.175, 0)` mm was saved: forward +X and left +Y, preserving
yaw and height. Table/rack raw measurements remain unchanged and validated.
See [workspace refinement validation](validation/camera_workspace_refinement_2026_12_08/report.json).
This refinement loads at the next controlled startup.

## Superseded: independent reference-pair alternative

For greater accuracy, measure an actual center independently and record its
matching nominal reported center at the same unmoved placement. Record XYZ
in millimeters. Do not pair different physical placements.

Generate a candidate using `tools/camera_extrinsics.py` with `--actual-mm X Y Z`,
`--reported-mm X Y Z`, and `--yaw-deg 2.44`. The CLI prints a disabled profile
by default. `--enable` emits an enabled profile; `--out` writes a new file and
refuses to overwrite an existing one. Replace the configured profile only after
reviewing the matching reference measurements. The reported coordinates must
come from the nominal, uncorrected model; do not fit another correction against
already corrected RViz coordinates.

For actual center `a`, nominal reported center `b`, and correction `Rz`, the
translation is `t = a - Rz*b`. The builder left-composes this rigid correction
with the nominal `base_link → camera_link` transform after importing CAD:
`T_corrected = [Rz, t] * T_nominal`. This corrects orientation and position
together without assuming that “toward base” means base -X or camera -Z.
It preserves the RGB/depth optical subtree, arm kinematics, rack transforms,
payload representation and bounded wrist-roll override.

The standalone AprilTag demo's former 8.6 mm reported-Z adjustment is disabled
and must not be added to the ROS tracker. The tracker continues to use the shared
robot description as its sole camera TF authority. A calibration profile does
not automatically mark camera extrinsics or nominal tag geometry verified.

After fitting, rebuild with `python3 tools/build_arm_model.py` and install through
the usual workspace build. An existing ROS session retains its loaded model;
load the correction at the next controlled startup, never by restarting powered
hardware solely to refresh RViz. The installed URDF is a symlink to the source
model on this workstation. Saved table/rack signatures were preserved with
`tools/migrate_camera_references.py`, which first proves that only the fixed
camera mount origin changed, verifies prior signatures, and backs up both
profiles. Raw measurements, arm zeros/limits, tool and rack geometry are
unchanged. Other model changes are rejected by this migration.

Validate the corrected platform center and yaw at multiple independent workspace
locations before enabling registration for motion. A position error that grows
with distance can indicate tag scale/layout or intrinsics rather than a rigid
mount offset. The present observation does not prove which physical source is
responsible. No robot motion or camera stream is started by the fitting tool.
