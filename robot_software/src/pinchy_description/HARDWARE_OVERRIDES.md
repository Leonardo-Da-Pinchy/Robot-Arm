# IMPORTANT — preserve the wrist-roll override

`config/joint_limit_overrides.json` overrides source CAD wrist-roll travel to
**−200°…+200°** after the owner removed the mechanical tab. Reapply after every
CAD/URDF import; `tools/build_arm_model.py` does this deterministically.
Keep the joint bounded/revolute and preserve other joint limits. Requires native
multi-turn absolute servo configuration and confirmed zero-anchored tracking.
See `robot_software/docs/wrist_roll_400_degrees.md` and `AGENTS.md`.
Physical range/coverage are not qualified by changing these bounds.
