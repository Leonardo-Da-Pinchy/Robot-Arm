TEAM B2 - FILES OF 2 DEC 2026

WHAT CHANGED SINCE 30 NOV
Pen rack (the marker holder)
- The three pens stand in a straight row along the base's length, out to the robot's left, 3 in (76.2 mm) apart:
  123, 199 and 275 mm from the arm's turning axis. Black and red full-size pens nearest, the blue Mini at the far end
  (the hand takes the Mini lower, so the arm still reaches it there). Nothing stands forward of the base.
- Still its own part on the same key, so the base printed on 1 Dec takes it. 223 mm long, 32 mm tall. Each pen's
  nose rests on a small hole and a ring grips its grip with 0.2 mm of room a side: it tilts about 1 deg at most.
- Being printed on 2 Dec night, in PETG (Plate 33).
Base
- Not changed since 30 Nov (camera 2.5 in further out, key for the pen rack).
Platform and objects
- Every object has 4 pegs (10 mm across, 12 mm long) and the platform has 4 plain holes (10.6 mm): an object can
  face any of 4 ways.
- Printed on 2 Dec in PETG (Plate 31). The pegs fit a bit loosely (0.3 mm of room a side, as drawn). A turn of tape
  round each peg takes that up.
URDF
- The pen holes (pen_hole_1..3, the mouths at the rack's top, and pen_hole_1..3_tip) are at the new row.
- The hand is now the open hand printed on 2 Dec (block on three rods, force sensor on top, foam above it). The
  pen tips are where they were: same clamp, seat and height as hand A. Read README.txt in folder 1 first.

FOLDERS
1 - URDF for ROS 2   so101_pen_arm_urdf.zip holds so101_pen_arm.urdf with its meshes/ folder (base, pen rack,
                     camera holder, hand, arm). so101_pen_arm_frames.urdf is the same robot as frames only.
2 - Base and pen rack   SolidWorks 2026 part files and STL (mm), all in the base part's own frame: opened together
                     they sit where they go. Cam_Ring is the spacer for a camera screw that is too long.
3 - Platform and objects   STL (mm). objects_v2.py is the Python script that draws them (manifold3d); the .md file
                     lists every size.
4 - Print            For the Bambu Lab A1, 0.4 nozzle. PLA and PETG versions; the PETG ones use Bambu's Generic
                     PETG preset (nozzle 255, plate 80). Plates 28 / 29 are the whole hand.
5 - Pictures
6 - End effector     Every printed part of the hand, in mm, lying as it prints. Rods and keys come in four sizes
                     (grooves, dots): keep the thickest rod that slides and the tightest key that pushes on.

NOT CHECKED
Reach and clearances are checked in the model, not on the arm. The rack being printed has not held real pens yet.
