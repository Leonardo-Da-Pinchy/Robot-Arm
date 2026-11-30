SO-101 PEN ARM - ROBOT DESCRIPTION (24 Nov 2026, team B2)

Replaces iteration_2_cad_4_arm.urdf of 8 Nov. The six joints keep their names and numbers. The end effector
changed, and the camera and the pen holder's holes are new.

FILES
so101_pen_arm_frames.urdf  Frames only, one file, needs nothing else. Use it for transforms.
so101_pen_arm.urdf         The same joints and frames plus the part meshes in meshes/ (keep that folder beside
                           it): for pictures, simulation and collision checks.
so101_pen_arm.png          The meshes file drawn by MuJoCo, the hand on pen hole 1.
frames.csv                 Every joint and frame as numbers.
build_arm_urdf.py          The script that wrote and checked all of this from the CAD (it needs the CAD folder).
On the Drive, so101_pen_arm.urdf, its meshes/ folder and the script are inside so101_pen_arm_urdf.zip.

FRAMES
base_link -> shoulder_pan -> shoulder_link -> shoulder_lift -> upper_arm_link -> elbow_flex -> forearm_link
  -> wrist_flex -> wrist_pitch_link -> wrist_roll -> wrist_roll_link -> pen_pitch -> pen_holder_link
pen_holder_link -> pen_tip, pen_tip_mini                       tip of a full-size Sharpie / the Mini in the hand
base_link -> camera_link -> camera_depth_optical_frame, camera_color_optical_frame
base_link -> pen_hole_1, pen_hole_2, pen_hole_3                the mouth of each hole, at the holder's top
base_link -> pen_hole_1_tip, pen_hole_2_tip, pen_hole_3_tip    where the stored pen's tip sits

Metres and radians. RPY is Rz(yaw) * Ry(pitch) * Rx(roll); each joint turns about its own z.
base_link is the official SO-101 base frame: x forward, y to the robot's left, z up. The arm's turning axis is
at x = +0.0388353 and the table top at z = -0.0024.

END EFFECTOR (changed)
The clamp hand (FS90) replaces the thumbscrew holder. Joint 6 is still pen_pitch (LeRobot's "gripper" motor) with
the same origin, axis and limits (-3 to +100 deg): at 0 the pen points along wrist_roll_link -z, and a positive
angle swings it toward wrist_roll_link +x. The FS90 that clamps the pen is not a joint here.
  pen_tip       (0, -0.15100, 0.0188) in pen_holder_link, rpy (pi/2, 0, 0); +z points out of the nib.
                It was (0, -0.149, 0.0188) on 8 Nov.
  pen_tip_mini  (0, -0.13665, 0.0188), same rotation.
Both hold for a pen clamped at the new pen holder as designed (see PEN HOLES). The pen rides on springs: pressed
on the paper its tip moves back by up to 6 mm, so for a full-size pen pressed in by c metres use y = -(0.151 - c).
With every joint at 0, pen_tip is at (0.46763, -0.00116, 0.25455) in base_link.

CAMERA (new)
The RealSense D455 in the printed holder on the base's right: level, looking 40 deg to the left of straight
ahead, lens 61.5 mm above the table.
  camera_link                 x out of the lens, y left, z up, at the left infrared imager (RealSense's depth
                              origin). In base_link: xyz (-0.01979, -0.07585, 0.05910), rpy (0, 0, 0.6981317).
  camera_depth_optical_frame  the same place; z out of the lens, x right, y down.
  camera_color_optical_frame  the colour sensor, 59 mm to the camera's right; z out of the lens, x right, y down.
                              In base_link it is at (0.01814, -0.12105, 0.05910). AprilTag poses from the colour
                              image are in this frame.
These are CAD positions. The holder has about 1 deg of play on its peg, the camera 0.5 mm in its pocket, and each
camera's colour sensor sits a little differently: calibrate against a tag at a known place before relying on it.
If the RealSense ROS driver is running it publishes its own optical frames under camera_link: remove the two here.

PEN HOLES (new)
For the base with the lower pen holder (Base_SO101_T.stl of 23 Nov: pens 30 mm apart, holder top 53 mm above
the table, z = 0.0506).
  hole  pen        mouth, pen_hole_N, xyz in base_link   stored tip, pen_hole_N_tip, xyz
  1     full-size  (0.01984, 0.12710, 0.05060)           (0.01984, 0.12710, 0.00060)
  2     Mini       (0.01984, 0.15710, 0.05060)           (0.01984, 0.15710, 0.00295)
  3     full-size  (0.01984, 0.18710, 0.05060)           (0.01984, 0.18710, 0.00060)
Every hole frame is turned half a turn about y (written rpy (pi, 0, pi) in the files): z points down into the
hole and x to the robot's rear. That is the pose of the pen tip frame when the hand takes the pen as designed
(hand's servo side to the rear, wrist straight above):
  full-size pen: bring pen_tip onto pen_hole_N_tip;   Mini: bring pen_tip_mini onto pen_hole_2_tip.
Then the hand's underside is 67 mm above the table for a full-size pen and 55 mm for the Mini.
The base already printed (Plate 5) is the older one: there holes 1 and 3 are at y = 0.1371 and 0.1771 and the
holder's top is at z = 0.0636; the stored tips are at the same heights, and pen_tip_mini does not apply.

REACH AT THE HOLES (from this model; not tried on the arm)
The arm reaches all three stored-tip poses with the pen upright and joint 6 at 0. Joint angles in degrees:
  hole 1: shoulder_pan -89.5, shoulder_lift -33.1, elbow_flex 31.1, wrist_flex 92.0, wrist_roll 93.2, pen_pitch 0.0
  hole 2: shoulder_pan -89.6, shoulder_lift -17.9, elbow_flex 23.6, wrist_flex 84.3, wrist_roll 93.2, pen_pitch 0.0
  hole 3: shoulder_pan -89.7, shoulder_lift -3.1, elbow_flex 3.0, wrist_flex 90.2, wrist_roll 93.1, pen_pitch 0.0
The wrist bend (wrist_flex, limit 95 deg) is almost used up there, so the arm cannot lift a pen straight up for
long. A full-size pen needs about 50 mm of lift to clear the holder.
  Lift available with the pen still upright:  hole 1 7 mm, hole 2 25 mm, hole 3 11 mm
  Least lean with the tip at the holder's top (all six joints free):  hole 1 7 deg, hole 2 4 deg, hole 3 6 deg
So a pen has to tilt a little as it comes out; plan that motion and try it on the real arm.

CHECKS THE SCRIPT RAN
- Both files read back give the same frames, and the six joints match the official SO-101 file.
- pen_tip and pen_tip_mini are where the CAD has the clamped pens' tips.
- The hand lowered over each hole as in the CAD's clearance check puts the tip frame exactly on the hole's tip frame.
- Meshes placed as in the file: holder on the base's peg (0.15 mm play), camera resting in its pocket, and a
  5 mm rod along each hole frame clears the base's 7 mm hole by 0.99 mm all round.
- MuJoCo reads the meshes file and puts every link and frame where our own reader does (to 5e-13 mm) at 25 poses.
These show the files match the CAD, not that the printed parts or the real arm do.

STILL TO DO ON THE REAL ARM
- Motor zeros and signs, as for the 8 Nov file. Joint 6's zero is the pen parallel to the wrist's roll axis.
- Camera pose (above), and the pen tip after a real pick: a pen clamped 1 mm higher has its tip 1 mm shorter.
- The pick-and-lift motion at the pen holder.
Effort and velocity limits are the official file's placeholders (10), not motor ratings. The hand's mass in the
meshes file is a rough estimate (46 g with a pen); the arm links' masses are the official ones.
Arm meshes: the official SO-101 (TheRobotStudio SO-ARM100, Apache-2.0). Camera mesh: Intel's D455 CAD.
