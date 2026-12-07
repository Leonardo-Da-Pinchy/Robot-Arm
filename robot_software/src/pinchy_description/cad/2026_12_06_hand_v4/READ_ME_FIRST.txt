TEAM B2 - FILES OF 6 DEC 2026

1 - URDF FOR ROS 2 (V4 HAND)
The robot description now draws the V4 hand: the first hand's sliding block and key in the new, longer frame
(printed 5 and 6 Dec in PETG). Only the hand's meshes changed. Every joint and frame, pen_tip and pen_tip_mini
included, is exactly as in the 2 Dec files: V4 bolts on with the same wrist plates and holds the pen's tail at the
same height.
so101_pen_arm_urdf.zip   so101_pen_arm.urdf with its meshes/ folder, the frames-only file, frames.csv, the picture
                         and the script that wrote and checked it. Read README.txt first.
The hand's mass in the file is an estimate (86 g with a pen), not weighed. V4 is bulkier than the open hand: taking
the far pen (hole 3) its rods pass 2.3 mm from the pen rack (5.1 mm with the 2 Dec hand).

2 - JETSON PLATE
The Jetson Orin Nano and the servo driver board on one upright plate behind the base. It clips into the square
window in the back of the base motor holder, where the official driver-board plate clips in now. The Jetson's
plugs face down, 46 mm above the table.
Jetson_Plate.stl     Lies face down as it prints. Four posts take the four small screws of the Jetson's own plastic
                     stand; the driver board goes on a wing to the robot's left on the official plate's four holes
                     (37 x 28 mm apart); a strip above the Jetson holds its two Wi-Fi antennas.
Jetson_Clip.stl      The official plate's clip tab, copied exactly, on a square stem.
Plate 44 ... .gcode.3mf   Both parts sliced for the Bambu Lab A1, 0.4 nozzle, Generic PETG (nozzle 255, plate 80):
                     1 h 57 min, 45 g. Not printed yet.
Jetson plate - 6 Dec.png  The robot from behind with the plate on, a close-up, a cut through the clip, and the two
                     parts as they print.
PUTTING IT TOGETHER
Take the Jetson off its stand and keep the stand's four screws. Push the clip's stem through the plate's square hole
from behind, screw the Jetson onto the four posts (its flange ends up trapped under the Jetson), screw the driver
board onto the wing, then snap the clip into the holder's window like the old plate.
THE ARM
Clear in drawing poses. It can hit the Jetson when the upper arm leans back more than about 60 deg from upright
(shoulder_lift about -75 deg or further in the URDF) or when the elbow and wrist fold the hand back over the robot.
Calibration takes every joint to its ends: calibrate with the plate off.
The Jetson plate is not in the URDF yet: the URDF still draws the official driver-board plate.
NOT PROVEN
That the snap holds the Jetson (about 250 g) with cables tugging from below; the driver board's real shape (a
stand-in shape was used); whether the antenna cables reach the strip.
