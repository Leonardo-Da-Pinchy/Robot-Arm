# Horizontal paper: retained 100 mm circle

December 8 test controls: **Drag tilt** is now editable in degrees and defaults
to **0°**, with approximate 2 kg reference force readout available for the first
physical test. [Tilt workflow](drag_tilt.md). The saved circle now selects
automatic pressure: after preview and Execute it seeks from its retained air
height to paper, regulates through the circle, and unloads. See
[automatic test instructions](tabletop_force_testing.md). Earlier air-only
instructions below are historical; loading the file alone never moves the arm.

December 8 recheck: the unchanged circle file now passes a complete calibrated-
mock preview at **0° tilt**, including approach, collisions and 4–18 mm/s timing.
Duration is 26.340 s; minimum modeled pen-pitch reserve is 1.85°. It was not
executed physically. See [preview report](validation/drag_tilt_2026_12_08/tabletop_circle_preview.json).
The November 24 failures below describe the earlier model/limits and are retained
as history. Loading files never moves the arm; this recheck changed no limits,
paper placement or physical calibration.

## Placement

Paper is US letter, with its **11-inch length along +X**, 8.5-inch width along Y,
and its near edge against the current CAD front feet. The shapes share the paper
center at Y=0. Distances below are in `base_link`:

| Datum | Distance |
| --- | --- |
| Front of current CAD feet from origin | **64.635 mm / 2.545 inches** along +X |
| Shape center beyond front feet | **139.700 mm / 5.500 inches** |
| Shape center from origin | **204.335 mm / 8.045 inches** along +X |
| Shape X bounds | 154.335–254.335 mm |
| Shape Y bounds | −50 to +50 mm |
| Assumed paper/table height | Z = −2.400 mm |
| Air-trace pen-tip height | Z = -3.000 mm (December 9; pen contact was recorded between about -6 and -10 mm commanded) |
| Square lift endpoint | Z = +12.600 mm (10 mm above the air trace) |

The horizontal surface's outward normal is **+Z**; the pen axis is **−Z**,
pointing down into it. In the current tool convention this is RPY [180°, 0°, 0°]
with free twist. Circle diameter and square side length are each **100 mm**.

The feet and height come from transformed vertices of the existing shared
`base_so101_v2.stl` collision mesh, including its URDF origin/rotation. They are
CAD-derived assumptions, not measurements of the ongoing base redesign. The
front is the furthest +X extent of all currently modeled base components.
New wings or other protrusions require a fresh datum check before use. The real
paper plane and physical TCP are still unmeasured; these are air traces, not
contact drawing or an instruction to lower the pen onto paper.

![Top-view paper placement and dimensions](validation/feasibility/tabletop_paper_2026_11_24/placement.png)

Reproduce the datum check without ROS or motor I/O:

```bash
python3 tools/inspect_paper_placement.py
```

## Current selectable example

Only **09 — Tabletop: 100 mm circle** remains in the example menu. It is one
continuous air curve with a 4–18 mm/s interior speed range, 80 mm/s² TCP
acceleration and 30 deg/s / 180 deg/s² joint caps.

The owner requested removal of the tabletop square, its eight side/lift point
sets and its grouped job on November 25. They are no longer installed examples.
Their historical inputs remain under
[retired examples](validation/feasibility/tabletop_paper_2026_11_24/retired_examples/)
for reproducing earlier reports. Square references below describe that history.

The opt-in scene `tabletop_paper_dry_run.yaml` adds a finite thin collision patch
for the assumed paper plane and retains the original example floor. It does not
change the live scene automatically or claim to model the full table/edges.
For a separate mock session:

```bash
ros2 launch pinchy_moveit_config mock_motion.launch.py \
  calibration:="$PWD/calibration/arm.json" \
  scene:="$PWD/src/pinchy_moveit_config/config/tabletop_paper_dry_run.yaml"
```

## Feasibility status

These are intentionally retained requested targets, **not executable qualified
examples under the current saved limits**. The full saved-limit mock previews
are recorded in the [validation bundle](validation/feasibility/tabletop_paper_2026_11_24/validation.md).
A separate CAD-limit center IK witness uses roughly 87° wrist flex; the saved
upper bound is approximately 63.90°. That witness also uses −2.76° pen pitch,
below the saved −0.703° minimum. A center witness is not proof that the full
circle/square will work after a range review. No new bound is inferred or applied.
Finite failed searches also do not prove global impossibility.

Review the actual wrist travel and tool/base geometry with the operator, then
repeat complete path, collision and speed checks at this placement. Physical
contact, tracking and full paper coverage remain verification work.

## November 24 assembly follow-up

The new T-base leaves the requested datum effectively unchanged: front foot
X=64.63546 mm and paper center X=204.33546 mm. The active nominal standard
Sharpie TCP is now 151 mm axial, uncompressed. Original paper examples stay
unchanged and unqualified physically. A separate hypothetical 38.1 mm robot
raise passes the full strict-normal circle and complete square-job mock preview;
see [analysis and limitations](assembly_2026_11_24.md#height-and-mini-study).
The 35 mm platform has pegs reaching 41 mm total height, so it is not a clear
flat paper surface without a suitable insert. No actual riser was installed.
