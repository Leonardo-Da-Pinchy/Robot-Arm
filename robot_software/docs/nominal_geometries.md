# Owner-selected nominal object geometries

The owner selected these three nominal geometries on November 14, 2026.
Dimensions are in millimetres. These supersede the earlier statement that no
nominal object sizes had been selected; object placement remains undecided.

| Geometry | Nominal dimensions | Intended orientation |
| --- | --- | --- |
| Flat panel | 100 × 100 mm drawing face; panel thickness TBD | Upright, face toward the robot. |
| Cylinder or straight-sided cylindrical mug | 85 mm outside diameter (42.5 mm outside radius) × 100 mm tall (November 24 supplied CAD) | Upright; any mug handle faces away from the robot. |
| Quarter pipe | 100 mm inner radius (200 mm inner diameter) × 100 mm axial length; 90° cross-section; 3–5 mm wall thickness if printed | Concave inside faces the robot; exact axis orientation TBD. This is a longitudinal quarter of a straight tube, not an elbow. |

The cylinder and cylindrical mug share one drawing-surface geometry. A mug's
handle still needs measured collision geometry; facing it away does not exempt
it from clearance checks. A tapered mug does not match the nominal cylinder.
The quarter pipe's exact wall thickness within the selected range must be fixed
before generating final solid collision geometry.

The design report's initial scope was a cylinder/cylindrical mug and explicitly
excluded concave surfaces. The owner now selects the plane and concave quarter
pipe as additional nominal geometries. This is an explicit scope addition, not
a claim that either is already implemented or qualified.

These dimensions do not establish supported drawing areas or reachable poses.
The previously suggested small drawing patches are test proposals, not approved
coverage limits. Position/orientation in base_link, seating/fixtures, the actual
tabletop and base-wing geometry, final pen/TCP, contact clearance and full
stroke/approach/retract feasibility remain to be established. The existing
80 mm-cylinder numerical studies do not validate a 100 mm tall drawing band,
front-180° coverage, concave drawing, or physical contact operation.

This records design choices only. It does not install collision objects into a
live scene, change calibration or safety behavior, authorize physical movement,
or close roadmap steps 11–12. Use the canonical [roadmap](implementation_roadmap.md)
and [motion-feasibility investigation](motion_feasibility.md) for next work.


[Proposed support concepts and expanded software evidence](validation/feasibility/surface_gate/validation.md)
are now available. They retain these object dimensions and are not approved
physical fixtures or placements. The plane and quarter pipe have full-width
boundary witnesses over 90 mm interior height; the cylinder's tested band is
120° (−75°…+45° at its assumed placement). Full front-180° requires a reviewed
placement/tool change or an explicit scope decision; it has not been accepted
as a smaller requirement automatically.

November 24: the supplied printable cylinder updates the nominal outside diameter
from 80 to **85 mm**; the platform body is **177.5 × 150 × 35 mm**, with pegs reaching **41 mm** total height. Historical Ø80
examples/studies remain explicitly Ø80. The new scene uses Ø85 conservative
geometry; neither placement nor physical drawing coverage follows from this
size update. See [supplied assembly](assembly_2026_11_24.md).

## December 2 supplied fixture set — received December 4

The new printable fixture set is cataloged separately: **120 × 120 × 35 mm**
platform, **60 mm cube**, **Ø70 × 80 mm cylinder**, **45° plane** (60 mm deep,
70 mm wide, heights 3–63 mm) and **R60 quarter pipe** (65 mm deep, 70 mm wide).
Each object has four 12 mm downward pegs; peg length is not added to its
above-platform height. These are the current supplied CAD assets. The older
nominal targets and example paths above remain historical design/test cases
with their original dimensions; the new assets do not establish drawing coverage.
[Asset catalog, coordinate frames and storage](assembly_2026_12_02.md).
