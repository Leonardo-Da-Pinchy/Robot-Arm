# RGB platform tracking — December 1, 2026

## Scope and implementation

The owner requested a ROS wrapper of the existing D455 AprilTag program, then
specified estimating the platform from its known tag layout, with individual tag
TFs unnecessary. The node publishes camera/platform pose, optional existing-TF
base composition, one observed-platform TF, finite-life platform mesh/axes and
quality/stale status. No motor/controller/grabber action client, servo writer or
MoveIt mutation is implemented. Attached-object loading is a separate task 18a.

Rectification is extracted from the existing standalone program into one shared
module; the demo imports the same function and retains standalone execution.
The node uses detected corners for joint PnP rather than independently averaging
Euler angles or adding the demo's empirical Z correction. Positive depth,
reprojection, complete-tag inliers, duplicate IDs, quality and ambiguity are
checked. No covariance is invented. Stale/missing/invalid data stop TF/pose
publication and clear/expire markers; an old TF in a listener's buffer is not a
new detection. Global-time SDK stamps are used when aligned; a host-receipt
fallback is explicitly reported and cannot qualify registration. Old global
acquisition timestamps remain old and never fall back to fresh receipt stamps.

Owner IDs, viewed from above: **NNE=12, NNW=13, ENE=11, ESE=10, WNW=14,
WSW=15; SSE/SSW unknown**. Unknown slots are excluded. Black-square width
**23.8125 mm** is owner-confirmed. +X east, +Y north/front, +Z up; origin is plate
top center. CAD front face is 150 mm wide, depth 177.5 mm, thickness 35 mm.
STL bounds are CAD [-102.5,-75,0]…[75,75,41] mm; front face X=75 mm spans
150 mm in Y and plate Z=0…35 mm. The visualization maps that actual platform STL
into the new frame, including the CAD origin's 13.75 mm offset. No cylinder mesh
or attached object is loaded.

The persistent `calibration/platform_tags.yaml` is nominal: **3 mm black-edge
inset**, centered vertically, **layout_verified: false**. Actual tag-center/edge
measurements and camera-to-base calibration are still pending. Initial quality
thresholds (configurable, not metrology certification): hamming=0, decision margin
20, max corner error 3 px, RMS 2 px, at least two tags, max age .25 s.

## Verification

- Four affected packages built successfully (`build.txt`).
- **10 platform tests passed** (`platform-tests.txt`): owner slot map and unknown
  exclusions; full-pose recovery from each known face; multi-face bad-tag
  rejection; noise/quality/unknown/duplicate/missing tags; invalid layouts;
  actual pyapriltags detection on a perspective-rendered image with independent
  corner/pose convention checks; stale estimate not restamped/published, including globally timestamped camera
  frames older than two seconds; isolated
  ROS TF/base composition and tag-loss invalidation; both complete mock app
  compositions with synthetic-only camera input.
- **9 shared startup/composition tests passed** (`shared-startup-tests.txt`).
  Both physical startup wrappers expose `--platform-tracking`, reviewed-layout
  and serial options. Existing startup/grabber protections are unchanged. Mock
  launches select synthetic perception, never a real camera.
- Shared RViz layout regression passed (`shared-layout-test.txt`); observed
  platform display is added to the common config. Existing windows need a normal
  restart/config reload to see newly added displays.
- Both installed startup `--help` invocations passed without motor access.
- `git diff --check` passed.

## Connected camera evidence

Connected camera: **RealSense D455, serial 213522254976**, RGB 640×480, 30 FPS
acquisition with 10 Hz target processing. The actual SDK reported inverse Brown
Conrady intrinsics; the shared map inversion converged to **0.001 px** residual.
The physical force sensor and arm were not accessed.

The first live attempt saw tags 12/13 but rejected the incorrect initial layout
axis assignment and/or its overly restrictive preliminary margin cutoff. The
independent tag diagnostic estimated 114.94 mm center spacing and 1.98° relative
rotation. Inspection of the STL confirmed north/front width 150 mm and depth
177.5 mm, correcting the initial reversal. The 3 mm assumed inset gives a
120.1875 mm nominal north-tag spacing; this difference remains physical calibration
work and must not be described as measured layout agreement.

After correcting the axis assignment and setting the explicit preliminary margin
threshold to 20, the final **15-second** check observed **111 camera frames,
111 valid platform fits and 111 platform pose messages** using 12/13. Last-fit RMS
was **0.989 px**, max corner error **1.677 px**, age **0.183 s**, with
**SDK global-time** stamping. `registration_ready` remained **false**. The isolated
hardware test intentionally had no invented camera/base TF. Both-app synthetic
composition separately verifies the shared robot model supplies base composition.

XYZ variation across that observation interval was approximately [0.045, 0.107,
0.053] mm standard deviation in camera coordinates. This is observed short-term
variation, **not absolute position accuracy**, since the layout/mount are not
physically calibrated. No physical platform movement or independent ground-truth
comparison was performed. Other faces were tested synthetically, not claimed
physically observed.

All live checks stopped their own camera node cleanly. No RGB images were saved;
reports, pose/status records and logs are archived. No physical motor goal,
torque, PWM or servo firmware command was sent. The existing control session was
not restarted by the agent. See [usage and calibration boundaries](../../platform_tracking.md).

The same mock-launch tests passed after scoping the control include to prevent its
`rviz:=false` argument from overriding the application view. The final planning
comparison also ran an actual RViz process in both cases. This launch-scope fix
does not change physical controllers or their settings.
