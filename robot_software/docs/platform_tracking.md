# RGB AprilTag platform tracking

`pinchy_perception` reuses the RealSense D455 RGB/rectification path from
`apriltag/apriltag_test.py`, detects tag36h11 corners, and jointly estimates one
platform pose. It publishes a live platform TF/marker, pose and explicit quality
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

Platform origin: center of the rectangular plate's **top surface**, excluding
the peg height. **+X=east, +Y=north/front, +Z=up**. On the north/front face,
NNE appears on the viewer's left, matching the owner's description.

| Face | Positions and IDs |
| --- | --- |
| North/front | NNE **12**, NNW **13** |
| East | ENE **11**, ESE **10** |
| West | WNW **14**, WSW **15** |
| South | SSE **unknown**, SSW **unknown**; excluded from estimation |

Black-square width is owner-confirmed **23.8125 mm**. The configurable nominal
layout template is `src/pinchy_perception/config/platform_nominal.yaml`; the active
copy is saved as `calibration/platform_tags.yaml`. The actual STL's
north/front face is **150 mm wide**; depth is **177.5 mm**, plate thickness
**35 mm**, pegs reach **41 mm**. The former drawing-envelope listing
177.5 × 150 mm was not a north/east axis assignment. The STL is oriented into
this platform frame for visualization, including its origin's 13.75 mm offset.

Default black-edge inset is **3 mm**, with tags centered vertically. This is a
**nominal assumption**, not a measured installed placement. Each face can override
it with `face_edge_insets_m: {north: ..., east: ..., west: ..., south: ...}` under
`rectangular_8`. Arbitrary/asymmetric placements can instead supply explicit
`tags: [{id, size_m, xyz_m, rpy_deg}, ...]` and omit `rectangular_8`.
Tag orientation must agree with AprilRobotics' decoded tag-local axes, not merely
the printed ID caption; per-tag transforms are supported for rotated prints.

The active config leaves `layout_verified: false`; its current geometry remains
nominal. Update that profile after physical measurement, or select another with
`--platform-layout`. `PINCHY_PLATFORM_LAYOUT_CONFIG` also overrides the default.
Never label the nominal template as a measured calibration. Dimensions,
actual tag centers/rotations and camera mounting need physical verification.

## Open camera alignment check

The owner observes a slight apparent offset, possibly angular. Its magnitude
and cause remain unmeasured. Roadmap step 18 tracks checking camera/base
extrinsics, installed tag geometry and independent physical references before
applying a correction. The observation does not yet identify which transform
or measurement is responsible.

## Estimator and data contract

- Single camera owner: D455 RGB 640×480 at 30 FPS, current-stream factory
  intrinsics, the existing SDK-aware rectification maps. Process latest frames
  at a configurable **10 Hz** by default with two detector threads; do not queue
  old images behind planning work. No depth reconstruction is used.
- Reuse decoded IDs/corners. Match known IDs to their 3D platform corner layout
  and solve a joint PnP fit; reject low-quality/hamming-corrected observations,
  unknown IDs, duplicate configured IDs, insufficient tags and bad geometry.
  Unknown south slots never become invented IDs.
- Use complete-tag inliers from RANSAC, refine the accepted board pose, check
  positive depth/reprojection and reject materially different near-equal planar
  solutions. At least **two reliable configured tags** are required by default.
  Initial configurable thresholds: decision margin 20, max corner error 3 px,
  RMS 2 px. These need physical tuning; they are not accuracy certificates.
- The old demo's empirical 8.6 mm Z correction remains in that demo; it is **not**
  silently applied to the platform fit or interpreted as camera mounting.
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
| `/pinchy_perception/status` | JSON validity/reason, timestamps/age, used/rejected IDs, reprojection errors, layout signature, calibration flags and camera metadata. |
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
