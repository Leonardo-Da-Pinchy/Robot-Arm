> Current model: the owner-authorized [December 4 V2 hand](hand_v2_integration.md)
> uses nominal Sharpie TCP **(−0.070206, −166.548363, 18.779862) mm** in the holder.
> `pointer_tip` and `pen_tip` remain coincident, +Z out of the nib; `tool0` is
> unchanged. Older 151 mm / Mini numbers below describe the previous hand.
> Physical tip/compression remain unverified; Mini is historical analysis-only.

# Active end-effector point

The active tool is the **standard Sharpie nominal uncompressed CAD nib** from
the November 24 assembly. Existing clients continue using `pointer_tip`,
coincident with `pen_tip`. Physical nib seating and spring compression remain
unmeasured; `physical_tip_verified` remains false.

| Frame | Meaning |
| --- | --- |
| `base_link` | Existing robot reference; positioning-joint mappings unchanged. |
| `tool0` | Sixth-axis mounting origin, coincident with `pen_holder_link`. |
| `pen_tip` / `pointer_tip` | Standard Sharpie nib: holder XYZ `(0, −0.151, 0.0188)` m. |
| `pen_tip_mini` | Analysis-only Mini nib: holder XYZ `(0, −0.13665, 0.0188)` m. |

Both nib frames use RPY `(π/2, 0, 0)` and +Z points out of the nib.
The standard offset length from the servo-link origin is approximately 152.17 mm
(151 mm axial and 18.8 mm transverse). At zero joints the standard nib is about
`(0.46763, −0.00116, 0.25455)` m. Up to 6 mm source spring compression must be
calibrated at the intended force. Mini reduces axial projection by 14.35 mm.

[Active tool configuration](../src/pinchy_description/config/active_tool.json)
and [deterministic builder](../tools/build_arm_model.py) feed the shared runtime
model. The old 149 mm / 5 mm-compression proxy is historical and remains archived
in CAD 4 sources; it is no longer the active assembly.
See [assembly/camera/holder details](assembly_2026_11_24.md).

## Inspect without moving physical motors

From a prepared ROS terminal:

```bash
ros2 launch pinchy_bringup mock_control.launch.py rviz:=true sliders:=true
```

In a second prepared terminal on the same ROS domain:

```bash
ros2 run tf2_ros tf2_echo base_link pointer_tip
```

The cyan dot follows the model's pointer end. TF axes can be inspected by
expanding RViz's TF display and enabling frame names. Normal physical startup
also publishes this frame from measured joint states after loading the updated
model; an already running publisher retains its previous description until
restarted. This addition itself issues no motor commands.

## Validation and remaining physical checks

The updated model tests compare supplied nominal frames, preserved six-joint
transforms and ranges, meshes/scales, source hashes and FK at 107 configurations.
Mock and generated-PTY job executions use the same live model and independent
MoveIt FK. See [current validation](validation/peripherals_jobs_2026_11_24/validation.md).
Physical nib/base/camera agreement and contact remain unqualified (steps 13,
13a, 23–24). Existing running physical processes retain their loaded model;
load changes at the next normal controlled startup.

## Why the TF tree contains several related frames

| Frames | Different reference points/conventions |
| --- | --- |
| `pen_hole_N`, `pen_hole_N_tip` | Holder mouth versus the seated pen's nib. Useful for future pickup height and extraction clearance; no automatic pickup is qualified. |
| `pen_holder_link`, `tool0` | The sixth-axis mount/reference; `tool0` is a compatibility alias at the same location. |
| `pen_tip`, `pointer_tip` | Nominal standard nib, plus the existing planning-interface alias at the same point. |
| `pen_tip_mini` | Alternative shorter-tool reference; not another installed pen. |
| `camera_link` | Body-axis convention (X forward, Y left, Z up), located at the D455's nominal left-IR/depth origin in this CAD. |
| `camera_depth_optical_frame` | Same nominal point, rotated into camera axes: X right, Y down, Z forward. |
| `camera_color_optical_frame` | RGB optical origin and camera axes, used by the RGB AprilTag demo. Nominally 59 mm from the depth origin. |

A frame can identify a point or axis convention without representing another
part or motor. All extra relationships above are **fixed**; the positioning arm
still has six actuated joints. In RViz, expand TF → Frames and disable unwanted
frame displays, or hide TF names/axes. Their transforms remain available to
planning/calibration even when hidden. The robot geometry is displayed separately.
