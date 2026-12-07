> Current runtime update: the owner authorized the separate December 4 V2 /
> Plate 38 / Key 1 hand on December 5. That overlay follows this base-only
> import. The December 2 EE in this raw export is still not used. See
> `../2026_12_04_hand_v2/registration.json` and `docs/hand_v2_integration.md`.

# IMPORTANT: selective import; keep the current end effector

The raw so101_pen_arm.urdf in this directory is source evidence, NOT the runtime
robot. The owner explicitly excludes its new open-hand EE/TCP changes.
Use tools/build_arm_model.py to generate urdf/pinchy_arm.urdf.

Import only base_link/camera_link visual+collision meshes and camera/pen_hole
fixed joints. Retain CAD 4 six-joint kinematics/inertias/limits, November 24
EE/TCP and the active-tool profile. Always reapply the bounded wrist_roll
±200-degree override from config/joint_limit_overrides.json. Never import the
source's placeholder velocity/effort ratings or revert pen_pitch calibration.

Fixture resources/catalog and preserved originals are documented in
robot_software/docs/assembly_2026_12_02.md. New platform tag positions are pending;
keep owner IDs and the legacy layout separate. Deferred EE and print-ready files
remain in the original Downloads ZIP, indexed by provenance.json.
