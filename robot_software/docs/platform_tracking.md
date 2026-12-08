# RGB AprilTag platform tracking

`pinchy_perception` reuses the RealSense D455 RGB/rectification path from
`apriltag/apriltag_test.py`, detects tag36h11 corners, and estimates one platform
pose from exactly one same-face tag pair. It publishes a live platform TF/marker, pose and explicit quality
status. It does **not** move the robot, modify MoveIt obstacles, load an attached
object, or retarget an existing drawing. These remain separate registration/job
integration work.

## Run

From the prepared ROS workspace, attach to a running motion/jobs session:

```bash
ros2 launch pinchy_perception platform_tracking.launch.py
```

Or include the tracker in either normal guided startup:

```bash
ros2 run pinchy_motion start_motion --platform-tracking
ros2 run pinchy_jobs start_jobs --platform-tracking
```

The tracker launcher now opens **Pinchy camera — AprilTag detections** by
default. It shows the rectified RGB stream, detection outlines and IDs. Green
outlines identify tags used in the platform fit; amber identifies other
detections. This color does not certify the physical registration. Closing the
window leaves tracking running. Use `camera_view:=false` for headless launch;
guided startup's `--no-gui` suppresses this view as well.

To reopen just the image window on an **already running tracker**, use the same
ROS domain/environment as that session:

```bash
ros2 run pinchy_perception camera_view
```

This viewer subscribes to the existing tracker and enables its debug-image
parameter; it never opens another camera. It replaces stale images with an
unavailable message rather than retaining a frozen camera picture.

Do not start two camera owners. The standalone camera demo must be closed before
using the tracker. An optional `--platform-layout /absolute/path/layout.yaml`
and `--camera-serial SERIAL` select the reviewed layout and D455. Tracking is
opt-in; ordinary startup still works without it. The shared RViz config includes
**Observed drawing platform**. A running RViz keeps its loaded config: add a
MarkerArray on `/pinchy_perception/platform_markers` or use the next normal
startup to load the updated view. Orange means nominal/unverified geometry; green
requires the explicit registration flags and a base transform. No extra tag TFs
are broadcast. An observed platform frame alone is not a motion authorization.

A complete mock launch uses synthetic perception, not the physical camera:

```bash
ros2 launch pinchy_jobs mock_jobs.launch.py platform_tracking:=true
```

`source:=synthetic` on the standalone perception launcher also uses synthetic
corner observations and always reports `registration_ready: false`.

## Owner's tag assignment, viewed from above

The active platform is the owner's new **4 11/16 × 4 11/16 inch square**.
Origin: center of its **top surface**. **+X=east, +Y=north/front, +Z=up**.
The confirmed face order is counterclockwise around the platform starting with
16/17 north/front. Lower IDs are on the left when looking straight at each
face from outside; decoded print-axis orientation still needs physical checking.

| Face | Positions and IDs |
| --- | --- |
| North/front | NNE **16** (left), NNW **17** (right) |
| East | ESE **22** (left), ENE **23** (right) |
| South | SSW **20** (left), SSE **21** (right) |
| West | WNW **18** (left), WSW **19** (right) |

The new template is `src/pinchy_perception/config/platform_square_16_23.yaml`;
the active copy is `calibration/platform_tags.yaml`. Body dimensions are
**119.0625 × 119.0625 × 31.75 mm**. Bottom Velcro adds **1.5875 mm**, giving
**33.3375 mm** top height above its seating surface at that nominal thickness.
Tag centers are assumed midway up the rigid body, Z=**−15.875 mm** relative
to the top; Velcro does not shift them toward the body's bottom. Compression
and exact vertical tag placement remain unverified.

Black-square width is owner-confirmed **23.8125 mm** for the new prints.
Default inset is **1.5875 mm (1/16 inch)** from each face edge to
the black-square edge. IDs **18**, **19**, and **22** instead use **3.175 mm
(1/8 inch)**. `slot_edge_insets_m` records these independently: especially,
the 22/23 pair is asymmetric, and its midpoint is not the face center.
Insets are owner approximations measured to the black square, as confirmed.
Recorded image pairs and the confirmed black-square size now supply center
separations **north 82.709 mm**, **west 81.36 mm**, **south 82.686 mm**, and
**east 83.155 mm** under `face_pair_spacing_m`. These replace approximate
inset-derived separations while preserving each nominal midpoint, including
the asymmetric 22/23 midpoint before applying an installed-face datum.
The refinement bounds remain ±10% around the
calibrated values. Exact installed edge clearances and absolute pair midpoints
remain unverified; image fits do not certify physical placement.
Face-wide overrides remain available through
`face_edge_insets_m`. Arbitrary placements can instead supply explicit
`tags: [{id, size_m, xyz_m, rpy_deg}, ...]` and omit `rectangular_8`.
Tag orientation must agree with AprilRobotics' decoded tag-local axes, not merely
the printed ID caption; per-tag transforms are supported for rotated prints.

The active config leaves `layout_verified: false`; its current geometry remains
nominal. Update that profile after physical measurement, or select another with
`--platform-layout`. `PINCHY_PLATFORM_LAYOUT_CONFIG` also overrides the default.
Never label the nominal template as a measured calibration. Dimensions,
actual tag centers/rotations and camera mounting need physical verification.
RViz now shows the supplied rounded `Platform_v3.stl`. Its source dimensions
are 120 × 120 × 35 mm; anisotropic display scale registers the mesh to the
owner's measured 119.0625 × 119.0625 × 31.75 mm body, with top-center at zero
and Velcro below. This is display geometry, not a qualified collision model.
The six newly supplied standalone object URDFs/meshes are cataloged in
`pinchy_description/config/fixtures_2026_12_08.json`; no fixture is welded into
the robot or automatically inserted into the planning scene.
`platform_nominal.yaml` retains the historical 12–15/10–11 rectangular layout
for reference and legacy tests; it is no longer the fallback for normal startup.

## Camera alignment and planar tracking

The saved camera pose now comes from three noncollinear physical 100 mm grid
references, with three additional placements held out. The maximum held-out
corner error is below 1.664 mm in captured-frame replay. Both full camera rotation
and horizontal position are fitted together; the camera sensor height remains
anchored to the model. See [camera calibration](camera_to_base_calibration.md)
for evidence and limitations. The new shared description and tracker must load
together at controlled startup; the powered robot stack was not restarted.

The active `position_constraint` fixes the platform top-center to fitted base
Z=0.0306952303 m, eliminating height/XY coupling during flat workspace slides.
Status exposes `position_constrained` and `tracking_plane_z_m`. This is a fitted
tracking datum, not table/contact qualification. Missing TF or a camera TF
inconsistent with the saved rigid-camera profile invalidates tracking.
Continuous in-plane rotation is measured without disabling these constraints.
Disable both position and orientation constraints for arbitrary 3D pose work.

Planning startup retains the usual 3D Orbit view, including with platform
tracking enabled. `platform_grid_view:=true` explicitly selects the optional
`Platform grid (orthographic)` preset in the shared RViz configuration.
Use orthographic projection to assess grid alignment
without elevated-platform parallax. Independent physical qualification of
other face pairs and contact geometry remains separate from these checks.

The south pair 20/21 and east pair 22/23 have installed-face body datums under
`face_registration`, fitted to the reported grid-aligned (3,2) placements.
Each transforms only its pair's configured local geometry, preserving the camera
transform and north/west geometry. Its target is the visible gray
grid intersection X=0.3,Y=-0.1 m; the initial blue-boundary target was 4.63529 mm
off in X and is superseded. Pose and actual STL edge bounds are checked
against the gray lines. This is one physical placement; other south-face
positions/angles remain independently unqualified. The current east-face live
check places actual rendered edges within 0.202 mm of the gray lines. See
[east-face/grid validation](validation/platform_east_face_2026_12_08/validation.md) and
[south-face registration](validation/platform_south_face_2026_12_08/validation.md).
`tools/calibrate_platform_face.py` fits a supplied confirmed body pose offline;
it does not operate the camera/robot or apply changes automatically.

The latest high-resolution calibration investigation is **incomplete**: a new
endpoint fit failed image checks and was not applied. The owner ended further
measurement steps. Earlier single-point alignment figures must not be read as
workspace-wide accuracy. See [current evidence and limits](validation/platform_south_hd_2026_12_08/validation.md).

## Estimator and data contract

- The active platform uses **planar tracking with continuous measured yaw**.
  `orientation_constraint.mode: planar_yaw` holds roll/pitch level and measures
  arbitrary yaw, instead of restricting it to quarter turns. The calibrated
  `position_constraint` still holds top-center height constant. Each same-face
  pair supplies PnP yaw seeds; bounded pixel refinement jointly fits horizontal
  translation, continuous yaw and optional tag separation. Depth, spacing,
  reprojection, ambiguity, detection quality and freshness checks still apply.
  The active `preserve_position_within_m: 0.002` retains the pre-yaw grid
  translation when the original and continuous-yaw image fits differ by no
  more than the configured ambiguity gap and their positions differ by at most
  2 mm. Measured yaw is kept; it is not snapped. The combined pose is checked
  again against the original depth/reprojection limits, with accurate reported
  residuals. If the original grid fit is incompatible or outside that bounded
  neighborhood, use continuous planar fitting. This is an explicit trusted
  position prior, not a new camera transform or spatial correction table.
  Status exposes `position_preserved` so consumers can distinguish that case.
  Status exposes `yaw_measured: true`; `orientation_constrained` refers to
  level roll/pitch, not locked yaw. The earlier exact grid orientations remain
  available with `mode: fixed` and `yaw_offsets_deg: [0,90,180,270]`.
  Measured yaw can have image noise and systematic residual error; it no longer
  promises mathematically zero rotation during a slide. Missing/mismatched
  camera TF invalidates tracking rather than falling back to an uncalibrated
  fit. Arbitrary 3D tilt/height requires disabling both layout constraints.
  Continuous yaw now uses known corner-height ray intersections for initialization,
  avoiding unconstrained planar-PnP branches. South 20/21 spacing is fixed after
  multi-reference fitting; other configured faces retain bounded spacing fitting.
  Fixed-orientation fitting uses linear normalized projection equations for
  translation/spacing, followed by bounded pixel refinement with an analytic
  Jacobian. It does not run iterative planar PnP for each grid orientation.
  The previous repeated searches made otherwise valid results exceed the
  unchanged 0.25 s freshness limit and caused marker bursts. Captured failing
  frames now average about 3.8 ms estimation time. A camera-only reload restored
  continuous live tracking (139 marker updates, no deletes during the check).
  See [visibility timing and replay](validation/platform_visibility_2026_12_08/report.json).
  A linear seed outside the spacing interval is clamped and its translation
  re-solved before bounded pixel refinement; the seed itself is not an image
  fit and must not be rejected as one. Final spacing/depth/reprojection checks
  remain mandatory. The latest live 18/19 failures are recorded and replayed
  in [pair/grid-line validation](validation/platform_pair_grid_lines_2026_12_08/report.json).
- Single camera owner: D455 RGB 640×480 at 30 FPS, current-stream factory
  intrinsics, the existing SDK-aware rectification maps. Process latest frames
  at a configurable **10 Hz** by default with two detector threads; do not queue
  old images behind planning work. No depth reconstruction is used.
- Reuse all decoded IDs/corners, allowing three or more tags in view. Estimate
  from exactly one complete same-face pair: **16/17**, **18/19**, **20/21**,
  or **22/23**. Other visible tags remain in detections and do not contribute
  corners to that pose fit. Keep the previous pair while it passes all
  quality/pose checks; otherwise try complete pairs by largest projected tag
  area, with deterministic ID ties. Never combine tags from different faces.
  Explicit tag layouts identify eligible pairs by matching tag-plane normals
  and plane offsets, allowing rotated prints. Match the selected pair to its
  3D platform corner layout and solve a joint PnP fit; reject low-quality/hamming-corrected observations,
  unknown IDs, duplicate configured IDs, insufficient tags and bad geometry.
  All four faces of the new platform have configured IDs.
- Fit/refine all eight corners of the selected pair, check positive
  depth/reprojection and reject materially different near-equal planar
  solutions. Exactly **two reliable tags on one face** are required;
  `minimum_visible_tags` must remain **2**. No single-tag fallback is used.
  Initial configurable thresholds: decision margin 20, max corner error 3 px,
  RMS 2 px. These need physical tuning; they are not accuracy certificates.
- The active layout enables `quality.refine_pair_spacing`. Nominal installed
  tag spacing can otherwise be explained by the planar solver as a false
  rotation that varies with range. Fit one shared spacing parameter together
  with pose, preserving the owner-confirmed black-square size, print rotations,
  common face plane and nominal pair midpoint. Only the separation of the two
  centers varies; the fit is bounded to ±10% by
  `maximum_pair_spacing_change_fraction`. Fits reaching the bound are rejected,
  and all depth/reprojection/ambiguity checks still apply. Report nominal and
  fitted spacing in status; do not save fitted spacing as verified geometry.
  Spacing refinement itself does not lock yaw or certify the platform center
  when tags are asymmetric. The separate active orientation constraint above
  fixes grid orientation; measured mode remains available.
- The old demo's empirical 8.6 mm Z correction is now disabled. It was never
  applied to the platform fit. Focal length remains in the RGB intrinsics.
  The shared RGB optical TF now uses recorded, serial-bound factory internal
  extrinsics via `calibration/camera_optics.json`; physical mounting stays nominal.
- Publish rotation matrices as quaternions; the demo's displayed Euler labels are
  not used in TF. Parent is the existing **camera_color_optical_frame**, child
  **observed_platform**. The robot description retains sole camera-TF authority.
- Use SDK global-time acquisition timestamps when aligned to ROS time; otherwise
  explicitly report a host-receipt fallback. Capture age includes processing.
  Default freshness is **0.25 s**. Missing tags, camera failure, stale frames or
  invalid estimates stop pose/TF updates and expire/remove the visual marker.
  TF buffers may retain an older transform: consumers must check status/age and
  must not treat an old latest TF as a fresh detection.

| Topic | Contents |
| --- | --- |
| `/pinchy_perception/platform_pose` | Fresh valid `PoseStamped` in RGB optical frame. |
| `/pinchy_perception/platform_pose_base` | Same observation composed through existing camera/base TF, when available. |
| `/pinchy_perception/status` | JSON validity/reason, timestamps/age, visible/used/rejected/unused IDs, selected face, nominal/fitted pair spacing, reprojection errors, layout signature, calibration flags and camera metadata. |
| `/pinchy_perception/detections` | Timestamped decoded IDs, pixel corners and detector quality; diagnostic data. |
| `/pinchy_perception/platform_markers` | Platform STL and axes for RViz, with finite lifetime. |
| `/pinchy_perception/camera_info` | Rectified RGB calibration matching processing. |
| `/pinchy_perception/debug_image` | Optional annotated RGB image; enable `publish_debug_image:=true`. |

`registration_ready` requires tracking, base TF, verified layout and explicitly
verified camera extrinsics and aligned SDK acquisition time; synthetic mode
and host-receipt timestamp fallback can never qualify. Covariance is not
invented. This version does not bind a pose snapshot to a drawing or move/stop a
job based on it. That integration must account for stale/lost/moved registration
and noise without chasing the platform during contact.

Inspect current status:

```bash
ros2 topic echo /pinchy_perception/status
ros2 run tf2_ros tf2_echo base_link observed_platform
```

A brief isolated check (no robot control; no images saved):

```bash
python3 tools/check_platform_camera.py --hardware --seconds 15 --out /tmp/platform-camera-check
```

The current Jetson has OpenCV, pyrealsense2 and pyapriltags installed. The latter
two are camera/detector SDK dependencies outside the ROS package itself. The
legacy standalone demo still runs and imports the same rectification helper;
its camera is not started by importing the module.

See [platform validation](validation/platform_tracking_2026_12_01/validation.md)
and [planning latency results](validation/planning_latency_2026_12_01/validation.md).
The [pair-spacing regression and captured-frame replay](validation/platform_pair_spacing_2026_12_08/report.json)
tests range-dependent rotation from nominal spacing errors. The recorded
physical platform was stationary, so that replay does not establish that the
reported physical translation drift is resolved. Changes load when the camera
tracker restarts; no powered robot stack was restarted for validation.


Implementation references: [AprilRobotics tag-corner convention](https://github.com/AprilRobotics/apriltag/blob/master/apriltag_pose.c),
[OpenCV PnP and refinement](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html).
The hardware/SDK behavior above was checked against the installed Jetson code and
connected camera rather than assuming a different RealSense ROS driver's frames.

## December 2 assembly/fixture import — received December 4

The shared robot model now places the camera 63.5 mm farther right (−Y), with
unchanged nominal yaw/optical conventions. This is a CAD correction, not
measured extrinsic calibration; the reported angular offset remains open.
The new 120 mm square platform and four pegged objects are stored separately.
The owner explicitly retains existing IDs and defers new tag placement. The
active legacy rectangular layout is unchanged: it must not be combined with
the new square platform mesh or interpreted as that platform's registration.
[Selective import and asset catalog](assembly_2026_12_02.md).
