SO-101 PEN ARM - ROBOT DESCRIPTION (6 Dec 2026, team B2)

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
6 Dec: this is the V4 hand (printed in PETG on 5 and 6 Dec): the first hand's sliding block and key in a new,
longer frame. The frame bolts to servo 6's horns with the same plates as the open hand of 2 Dec. The block rides on
three printed rods with springs and carries the FS90 hanging upside down; the key on its horn pushes the pen into a
V. The pen's tail pushes a button above the block, and the force sensor sits on that button under the foam. A
full-size pen sticks out 79.5 mm below the hand and the Mini 32.8 mm, as with hand A (1 Dec) and the open hand:
same seat height and wrist plates, so pen_tip and pen_tip_mini did not move. Its meshes are in the meshes file; it
has no frame of its own.
  pen_tip       (0, -0.16655, 0.0188) in pen_holder_link, rpy (pi/2, 0, 0); +z points out of the nib.
                It was (0, -0.151, 0.0188) on 30 Nov and (0, -0.149, 0.0188) on 8 Nov.
  pen_tip_mini  (0, -0.11976, 0.0188), same rotation.
Both hold for a pen clamped at the new pen holder as designed (see PEN HOLES). The block rides on springs: pressed
on the paper its tip moves back by up to 5 mm, so for a full-size pen pressed in by c metres use y = -(0.167 - c).
With every joint at 0, pen_tip is at (0.48318, -0.00116, 0.25455) in base_link.

CAMERA (new)
The RealSense D455 in the printed holder on the base's right: level, looking 40 deg to the left of straight
ahead, lens 61.5 mm above the table.
  camera_link                 x out of the lens, y left, z up, at the left infrared imager (RealSense's depth
                              origin). In base_link: xyz (-0.01979, -0.13935, 0.05910), rpy (0, 0, 0.6981317).
  camera_depth_optical_frame  the same place; z out of the lens, x right, y down.
  camera_color_optical_frame  the colour sensor, 59 mm to the camera's right; z out of the lens, x right, y down.
                              In base_link it is at (0.01814, -0.18455, 0.05910). AprilTag poses from the colour
                              image are in this frame.
These are CAD positions. The holder has about 1 deg of play on its peg, the camera 0.5 mm in its pocket, and each
camera's colour sensor sits a little differently: calibrate against a tag at a known place before relying on it.
If the RealSense ROS driver is running it publishes its own optical frames under camera_link: remove the two here.

PEN HOLES (new)
For the pen rack of 2 Dec (Pen_Rack.stl, its own printed part keyed onto the base's left wing): pens 3 in (76.2 mm)
apart in a straight row along the wing's line, out to the robot's left: 123 / 199 / 275 mm from the arm's turning
axis (on 30 Nov they stood on an arc). The two full-size pens stand nearest, the Mini at the far end, which the arm
only just reaches. The rack's top is 32 mm above the table, z = 0.0296.
  hole  pen        mouth, pen_hole_N, xyz in base_link   stored tip, pen_hole_N_tip, xyz
  1     full-size  (0.01984, 0.12200, 0.02960)           (0.01984, 0.12200, -0.00040)
  2     full-size  (0.01984, 0.19820, 0.02960)           (0.01984, 0.19820, -0.00040)
  3     Mini       (0.01984, 0.27440, 0.02960)           (0.01984, 0.27440, 0.00195)
In every hole frame z points down into the hole. For holes 1 and 2 x is square to the line from the turning axis to
the hole, toward the robot's rear; for hole 3, at the end of the arm's reach, x points away from the robot (the hand
is turned a quarter turn there, so the wrist is on the robot's side of the pen). That is the pose of the pen tip
frame when the hand takes the pen as designed (the arm reaching straight out from its turning axis, wrist straight
above):
  full-size pen: bring pen_tip onto pen_hole_N_tip;   Mini: bring pen_tip_mini onto pen_hole_3_tip.
Then the hand's underside is 82 mm above the table for a full-size pen and 37 mm for the Mini.
The base printed in November (Plate 5) has the old straight row of holes; these frames are for the new rack.
The row runs straight out from the robot, so the arm reaches over the nearer pens to take a farther one. Least room
between the arm and the other pens and the rack on the way down (from this file's meshes):
  hole 1: 34.3 mm (wrist_roll_link Wrist_Roll_Follower_SO101_NoClaw.stl and pen 2)
  hole 2: 15.5 mm (pen_holder_link HandV4_Bottom.stl and pen 1)
  hole 3: 2.3 mm (pen_holder_link HandV4_Rods.stl and the rack)

REACH AT THE HOLES (from this model; not tried on the arm)
With the pen exactly upright and joint 6 at 0 the arm reaches hole  but stops 5.0 mm short of hole 1 and 2 and 3: the wrist
bend (wrist_flex) is at its 95 deg limit there. Angles of the nearest pose, in degrees:
  hole 1: shoulder_pan -89.6, shoulder_lift -34.0, elbow_flex 26.8, wrist_flex 95.0, wrist_roll 102.0, pen_pitch 0.0
  hole 2: shoulder_pan -89.7, shoulder_lift 3.0, elbow_flex -9.8, wrist_flex 95.0, wrist_roll 98.5, pen_pitch 0.0
  hole 3: shoulder_pan -94.0, shoulder_lift 37.3, elbow_flex -42.3, wrist_flex 95.0, wrist_roll 2.7, pen_pitch 0.0
The arm cannot hold the hand upright high above the table: the wrist bend (wrist_flex, limit 95 deg) runs out. So
the hand cannot slide straight down over a full-size pen that stands upright. With all six joints free, the least
the hand must lean from upright while it slides down over the stored pen, with 45 / 20 / 0 mm of the pen
still to go in (the last number is the pen seated):
  hole 1: 8.5 / 4.4 / 0.6
  hole 2: 7.2 / 4.2 / 0.0
  hole 3: 5.2 / 1.2 / 0.0
Since hand A the full-size pens sit 15.5 mm lower in the hand (their tails rest on its seat), so the wrist is that
much higher at the rack than on 30 Nov, when these leans were about 5 / 0 / 0 deg for the full-size pens.
  Lift available with the pen still upright:  hole 1 0 mm, hole 2 0 mm, hole 3 0 mm
  Least lean with the tip at the holder's top (all six joints free):  hole 1 6 deg, hole 2 5 deg, hole 3 3 deg
So a full-size pen has to tilt as it goes in and comes out, or stand leaning in the rack: a pen that leans 10 to
15 deg sideways (square to the arm's reach) can be taken with one straight slide along its own axis (cad/scripts/pick_lean.py).
Settle this, and try it on the real arm, before printing the rack.

CHECKS THE SCRIPT RAN
- Both files read back give the same frames, and the six joints match the official SO-101 file.
- pen_tip and pen_tip_mini are where the CAD has the clamped pens' tips.
- The hand lowered over each hole as in the CAD's clearance check puts the tip frame exactly on the hole's tip frame.
- Meshes placed as in the file: holder on the base's peg (0.15 mm play), camera resting in its pocket, and a
  5 mm rod along each hole frame clears the rack's 7 mm hole by 0.99 mm all round.
- MuJoCo reads the meshes file and puts every link and frame where our own reader does (to 5e-13 mm) at 25 poses.
These show the files match the CAD, not that the printed parts or the real arm do.

STILL TO DO ON THE REAL ARM
- Motor zeros and signs, as for the 8 Nov file. Joint 6's zero is the pen parallel to the wrist's roll axis.
- Camera pose (above), and the pen tip after a real pick: a pen clamped 1 mm higher has its tip 1 mm shorter.
- The pick-and-lift motion at the pen holder.
Effort and velocity limits are the official file's placeholders (10), not motor ratings. The hand's mass in the
meshes file is a rough estimate (86 g with a pen); the arm links' masses are the official ones.
Arm meshes: the official SO-101 (TheRobotStudio SO-ARM100, Apache-2.0). Camera mesh: Intel's D455 CAD.
