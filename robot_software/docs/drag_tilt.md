# Travel-following drag tilt

December 8 owner request: add an editable angle, **default 0 degrees**, for a
trailing nib during tabletop-circle testing. The Cartesian window and complete
job window now have a **Drag tilt** spin box, 0–15°, in degrees. In the job window
it applies to the selected drawing stroke; lifts retain their own orientations.
Changing the angle invalidates the preview. Loading an older file sets it to 0°.

0° follows the original supplied directions exactly. A positive angle leans
the barrel ahead along the direction of travel, so the nib trails. For +X travel
on a horizontal table the holder is above and ahead of the nib. The lean rotates
with travel around a circle; reversing travel reverses the lean. This implements
the [saved design](drawing_force_and_pen_tilt.md#2-pen-tilt-that-follows-the-stroke).

## Use

1. Load **09 — Tabletop: 100 mm circle** in the Cartesian window (or select a
   drawing stroke in the job window).
2. Keep **Drag tilt = 0°** for the initial baseline, as requested. Enter a positive
   angle for a comparison when desired; no nonzero angle is selected by default.
3. Use **Pen direction** mode, a continuous trace style, and the explicit
   **pen-up stroke approach**. The barrel is oriented before the stroke begins.
4. Plan, inspect the complete robot/pen preview, then execute through the existing
   gateway. Tilt never bypasses collision, joint bounds, rate, timing, Stop or
   physical contact guards. The saved circle now selects automatic pressure:
   the separate combined controller seeks from its saved air height to paper.
   See [automatic tabletop tests](tabletop_force_testing.md).

Point-set files and `PlanPath` carry `drag_tilt_deg`; omitted means 0. The CLI
reads the same file field. Complete jobs retain it in each stroke's `point_set`.
It is rejected for full-RPY/position-only modes, stopped visits, missing pen-up
approaches, sharp polyline corners and undefined cusp/reversal tangents.

With outward normal `n`, forward surface tangent `t`, and angle `a`, the pen's
holder-to-nib axis is `d = -cos(a)*n - sin(a)*t`. Input waypoint axes supply the
untilted normals. A centered **1 mm arc-length window** supplies the tangent,
projected onto the local tangent plane; open ends use a one-sided window and
closed paths wrap the window. This avoids using waypoint spacing as a heading
filter and makes the closed circle's first and last directions agree.
The requested XYZ curve, speed band and free axial twist are preserved.

The transformed direction field is used by continuous IK, whole-stroke start
selection, timing/interpolation checks, endpoint verification and RViz path
preview. A legal tilted direction alone does not establish a legal whole robot
path. Joint winding/reserve and pen/hand clearances remain part of preview.

## Force estimates during the test

The running monitor now selects
`calibration/df9_16_2kg_reference.json`: approximate visual samples from the
[manufacturer's 2 kg curve, page 3](https://atta.szlcsc.com/upload/public/pdf/source/20200331/C507286_C9533724BFEF4366BC883E883F93F809.pdf),
using the accepted 3.41 V resting reference and existing 10 kΩ pull-up divider.
The variant remains provisional per the owner's purchase recollection.
The graph's low end is joined to the resting zero anchor; a reference-only
±50 mV resting band handles small baseline fluctuations. That low-load region
is particularly approximate. No measured calibration is fabricated.

Both windows show `~... N (2 kg reference)`. ROS/logs publish `force_estimated`,
`force_source: manufacturer_reference`, and `force_status: reference_estimate`;
`force_calibrated` remains false. Saturated, stale and out-of-reference readings
do not become extrapolated forces. Existing voltage-based supervision remains
available, and automatic tabletop pressure correction is separately selectable.
Tilted axial readings
are not silently converted to normal force by dividing by a cosine.

An 8-second hardware ADC check produced **401/401 valid readings**, last voltage
3.418375 V, approximately 0 N at rest. No arm or PWM command was sent. See
[sensor report](validation/drag_tilt_2026_12_08/sensor_check.json).
The physical circle has not already drawn on paper. The automatic controller
has separately completed the saved circle against a mock compliant surface.
See [test workflow](tabletop_force_testing.md).

The retained circle also passed a complete **calibrated-mock preview at 0°**:
26.340 s combined duration, modeled interior speed 4.079–17.920 mm/s and 1.85°
minimum pen-pitch reserve. [Report](validation/drag_tilt_2026_12_08/tabletop_circle_preview.json).
A separate 3° tilted air stroke planned and executed through the existing mock
controller. These checks do not replace previewing the actual physical start,
paper height, scene and selected angle. The physical circle has not been run.
