# Current calibration investigation — incomplete

The owner stopped further physical measurements and requested finishing the
current work. No pivot calibration was performed. Alignment across the workspace
is **not fully resolved or physically qualified**.

The active camera uses its supported USB 2.1 profile, RGB 1280x720 at 15 FPS,
with matching factory intrinsics published in CameraInfo. Detection uses
quad_decimate=2 with edge refinement; the detector documentation says refinement
is ignored at quad_decimate=1. OpenCV uses one thread and the color frame queue
is bounded to one. The configured processing rate is 15 Hz. The original 0.25 s
freshness limit and image/depth/ambiguity gates remain. Native corners and all
visible IDs are retained; same-face pair selection remains.

Continuous planar yaw initialization now intersects image rays with each known
corner height before bounded pixel refinement. This avoids repeated unconstrained
PnP branches while retaining the calibrated camera transform and geometric
checks. The last shared camera description, factory optical transform, robot
control and raw rack/table references are unchanged.

South 20/21 uses the previously accepted two-reference 3D face datum with rigid
83.21209075 mm spacing, instead of changing spacing independently every frame.
Its earlier 640x480 reference data and qualification limits are retained under
../platform_south_face_2026_12_08/. The newer high-resolution endpoint fit failed
the unchanged 3 px corner check (maximum 4.0676 px) and was **not applied**.
`rejected_common_plane_fit.json` is a diagnostic candidate only.

Independent (3,1) checks showed residual position/angle errors, with displayed
edge error varying by processing mode. Prior single-placement submillimeter
results do not establish accuracy throughout the workspace. Both black squares
were confirmed flat; no physical tag relocation was requested or performed.
The inactive suggested placement profile was removed.

The latest live check, after loading the tested solver and camera changes, is
recorded in final_live.json. It is a diagnostic at the current reported (3,3)
placement, not an independent calibration proof. Layout/camera verification flags
remain false. No physical contact qualification or motion authorization is implied.

Tests passed for the ray/height solver, all four face pairs and arbitrary yaw,
rigid spacing, known/reference replays, rejected inconsistent references, actual
AprilTag corner conventions at sampling factors 1 and 2, SDK rectification and
serial binding, and synthetic ROS publication/tag loss. The perception package
build and launch argument inspection passed. Broader physical validation remains.

Final handoff: the high-resolution experiment did not give sufficiently reliable
pair detection/freshness in the final check, so defaults and the active launch
parameters were restored to RGB 640x480/30 FPS, 10 Hz processing. Higher-resolution
parameters and correct CameraInfo dimension reporting remain available explicitly.
The ray-height solver, rigid calibrated south spacing, bounded frame queue and
single OpenCV thread remain. The rejected HD fit was never applied. The final
HD check recorded up to 3.02 mm nominal corner error on the few accepted poses
and frequent loss of tag21. These are not success/accuracy claims. No further
physical measurements were requested after the owner's deadline instruction.
