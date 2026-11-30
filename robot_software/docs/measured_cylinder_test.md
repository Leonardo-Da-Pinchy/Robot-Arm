# Owner's cylinder on a platform

## Current raised air tests — November 25 recheck

After the owner reported both physical traces too low, examples 11 and 12 and
their matching jobs were raised **25.4 mm / 1 inch in Z**. Width, circle shape,
XY, orientations, speed band and acceleration remain unchanged. The saved
names now include **raised … air circle (+25.4 mm)**. Reload the example into
the queue and make a new preview; an already loaded queue retains its old points.

| Current test | Lowest modeled tip above assumed table | Trace center above table |
| --- | --- | --- |
| 11 — raised 3-inch air circle | 2.40625 inches | 3.90625 inches |
| 12 — raised 60 mm air circle | 2.72515 inches | 3.90625 inches |

This is an explicit diagnostic clearance offset, **not** corrected physical
registration or tracking. Both circles now extend above the real cylinder;
they are no longer centered vertically on it. Cylinder/platform collision
geometry stays at the supplied physical heights, rather than being raised to
make the offset look like a surface-writing path. The original geometry below
and archived inputs describe the unraised circles.

The live recheck confirmed the correct standard Sharpie TCP and correct requested
file heights, but measured a held encoder/model tip **10.252 mm below the
controller reference**. The active session also had only the generic floor
scene, with no cylinder/platform obstacles. The nib/table registration remains
unmeasured; this observation does not establish the full physical error or
its cause. See [live evidence and tests](validation/cylinder_height_recheck_2026_11_25/validation.md).
No physical movement was commanded during diagnosis.

## Original nominal geometry (before the clearance offset)

Point-set example **11 — Measured cylinder: 3-inch circle, TCP range 4–18 mm/s**
uses the November 25 owner measurements. The job menu also includes
**02_measured_cylinder_circle.json**, containing the same single stroke.

The additional **12 — Front cylinder: centered 60 mm circle** places the same
cylinder on the robot's forward centerline, **X=400 mm, Y=0**. Its surface
circle is centered at the cylinder's mid-height and at the face nearest the
robot (0° surface angle, rather than example 11's −15°). Its diameter is 60 mm
in unwrapped surface coordinates, leaving 12.06875 mm above and below the
circle. Speed remains 4–18 mm/s with 80 mm/s² acceleration, 30/180 joint caps
and a 5 mm air gap. Cylinder-center Z remains 71.41875 mm; the circle ranges
from Z=41.41875 to 101.41875 mm under the same assumed table datum.

The matching job is `03_front_cylinder_circle_60mm.json` and the opt-in scene is
`src/pinchy_moveit_config/config/front_cylinder_platform_dry_run.yaml`.
Here “straight in front of the origin” means aligned to +X with Y=0; the
cylinder is still 400 mm forward of the base origin. This is an additional
example; the earlier circle is retained. The same placement, scene and full-path
qualification limitations below apply.

| Quantity | Value |
| --- | --- |
| Cylinder diameter and height | 3 5/16 inches = 84.1375 mm each |
| Platform thickness above table | 1.25 inches = 31.75 mm |
| Cylinder top above table | 115.8875 mm |
| Circle width/height in unwrapped surface coordinates | 76.2 mm / 3 inches each, unchanged from example 08 |
| TCP speed band and acceleration | 4–18 mm/s; 80 mm/s² |
| Selected joint speed/acceleration caps | 30 deg/s; 180 deg/s², unchanged |
| Radial air gap | 5 mm |
| Circle center on side | Cylinder mid-height; −15° surface-angle center |
| Circle clearance from each rim | 3.96875 mm |

This is a circle in the cylinder's unwrapped surface coordinates, so its 3D
shape appears as a curved oval. Pen direction follows the inward surface normal,
with free twist and smooth through-point interpolation. It is one stroke with
a separately checked pen-up approach and explicit endpoint speed ramps.

## Placement and scene

Dimensions are measured inputs, but registration is still assumed. The example
retains the earlier cylinder center **X=400 mm, Y=100 mm** in `base_link`.
The table datum is the existing **Z=−2.4 mm** assumption. With those values,
the cylinder bottom is Z=29.35 mm, its center is Z=71.41875 mm and its top is
Z=113.4875 mm. The trace ranges from Z=33.31875 to 109.51875 mm.
If the real table or cylinder XY differs, update the placement before planning.

The matching opt-in scene is
`src/pinchy_moveit_config/config/measured_cylinder_platform_dry_run.yaml`.
It uses the measured cylinder dimensions and platform thickness. Because the
platform footprint was not supplied, it uses an explicitly assumed
177.5 × 150 mm box envelope; actual platform, fixtures and table edges remain
to be measured. Loading a point set does not install its scene automatically.

For an isolated mock preview:

```bash
ROS_DOMAIN_ID=181 ros2 launch pinchy_moveit_config mock_motion.launch.py \
  calibration:="$PWD/calibration/arm.json" \
  scene:="$PWD/src/pinchy_moveit_config/config/measured_cylinder_platform_dry_run.yaml"
```

Load example 11, plan the complete queued path and inspect its preview. This new
height/radius needs its own complete IK, collision and timing approval; the old
cylinder's successful runs do not qualify it. All saved points remain pen-up.
No physical contact, actual speed or drawing accuracy is established here.

The tabletop circle (09) remains available. The tabletop square, its lifts and
its grouped job were removed from active examples at the owner's request;
historical inputs and reports remain under `docs/validation/`.

See [geometry, UI and mock-launch checks](validation/measured_cylinder_2026_11_25/validation.md).
