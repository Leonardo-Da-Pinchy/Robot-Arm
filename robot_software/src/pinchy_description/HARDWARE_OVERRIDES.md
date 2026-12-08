# IMPORTANT — preserve the wrist-roll override

`config/joint_limit_overrides.json` overrides source CAD wrist-roll travel to
**−200°…+200°** after the owner removed the mechanical tab. Reapply after every
CAD/URDF import; `tools/build_arm_model.py` does this deterministically.
Keep the joint bounded/revolute and preserve other joint limits. Requires native
multi-turn absolute servo configuration and confirmed zero-anchored tracking.
See `robot_software/docs/wrist_roll_400_degrees.md` and `AGENTS.md`.
Physical range/coverage are not qualified by changing these bounds.

## IMPORTANT — December 2 selective assembly import

The owner explicitly deferred the new end effector. Keep the November 24 hand,
its collisions/inertias and Sharpie TCP `(0, -0.151, 0.0188)` m. Do NOT adopt
`HandOpen_*` geometry or the source's -0.166548361 m full-size tip. Import only
the base/camera visual+collision meshes and camera/pen-rack fixed joints.
See `cad/2026_12_02/INTEGRATION_POLICY.md` and
`robot_software/docs/assembly_2026_12_02.md`. Reapply the wrist override above
AFTER all dated overlays. This exclusion remains until the owner authorizes
an EE update; receiving another complete URDF does not supersede it.

## CURRENT EE — authorized December 5, 2026

The owner has now authorized the **December 4 V2 / Plate 38 / Key 1** hand.
This supersedes the old EE deferral above for this specific bundle, not the
December 2 `HandOpen_*` export. Source and immutable hashes are in
`cad/2026_12_04_hand_v2/`; `tools/build_hand_v2_assets.py` verifies the common
wrist mount and derives meshes/registration. `tools/build_arm_model.py` installs
those meshes and the derived nominal Sharpie tip, then reapplies the same
±200° wrist-roll override. Base/rack/camera and six positioning joints remain.

Nominal Sharpie TCP is now approximately **(−0.070206, −166.548363, 18.779862) mm**
in `pen_holder_link`. Source `registration.json` is authoritative for these
nominal numbers. The bare-face datum stays `(0,−87,18.8)` mm. Physical nib seating,
compression, mass/inertia and Mini geometry remain unqualified. Do not silently
restore the former 151 mm TCP or substitute another dated EE during future imports.

## CURRENT EE — December 6 V4 hand

On December 6, 2026 the owner asked to update the model with the **V4 hand**
URDF. This replaces the December 4 V2 overlay above. Source and hashes are in
`cad/2026_12_06_hand_v4/`. `tools/build_hand_v4_assets.py` checks that every
joint and frame matches the December 2 export and that the mount matches V2's.
`tools/build_arm_model.py` installs the `HandV4_*` meshes, the supplier inertial
estimate (86 g) and the `pen_tip`/`pen_tip_mini` origins, then reapplies the
±200° wrist-roll override. Sharpie TCP: `(0, -166.548361, 18.8)` mm in
`pen_holder_link`. The Jetson plate is not modelled. See
`robot_software/docs/hand_v4_integration.md`.

## IMPORTANT — removable Sharpie collision payload

The generated shared URDF preserves the supplied Sharpie mesh and rear-tail
collision under root `pinchy_payload` metadata. They are no longer permanently
part of the rigid hand. The motion server installs/checks them as an attached
object for loaded/unknown and general motion. Confirmed-empty attended pickup
uses a request-local removal; all rigid hand and environment collisions remain.
Reapply with tools/build_arm_model.py after imports; do not discard the payload
metadata or weld a second pen shape into the hand. See docs/pickup_payload.md.
This changes collision representation only, not TCP, zero, bounds or qualification.
