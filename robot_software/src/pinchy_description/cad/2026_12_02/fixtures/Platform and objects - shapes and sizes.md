# Drawing platform and objects (2 Dec 2026)

All sizes in mm. Frame: x away from the robot, y to the robot's left, z up; the origin is the middle of the platform on the table. In the robot's world frame the platform's middle is 240 in front of the arm's turning axis (x 180 to 300).
An object sits with its bottom on the platform's top (z 35), its middle over the platform's middle, and can face any of 4 ways.

| Part | File | Size (x, y, z incl. pegs) | Shape |
|---|---|---|---|
| Platform | Platform_v3.stl | 120.0 x 120.0 x 35.0 | square 120 x 120, top 35 above the table; upright corners rounded R8; 3 feet 16 across and 1.5 tall at (-42, -42), (-42, 42), (42, 0); 4 plain holes 10.6 across, 13 deep, nothing at their mouths, at (+-18, +-18); two 1-inch AprilTags (tag36h11 ids 0 and 1) on the front face, centres at y -36 and +36, 18.25 above the table |
| Cube | Object_Cube.stl | 60.0 x 60.0 x 72.0 | 60 cube; 4 pegs 10 across, 12 long, at (+-18, +-18) under its middle, each with a 1.5 rounded root sunk in a ring groove 13 across |
| Cylinder | Object_Cylinder.stl | 70.0 x 70.0 x 92.0 | 70 across, 80 tall, closed; 4 pegs 10 across, 12 long, at (+-18, +-18) under its middle, each with a 1.5 rounded root sunk in a ring groove 13 across |
| 45 deg plane | Object_45Deg_Plane.stl | 60.0 x 70.0 x 75.0 | 70 wide, 60 deep, rises 45 deg away from the robot from a 3 front lip to 63 at the back; 4 pegs 10 across, 12 long, at (+-18, +-18) under its middle, each with a 1.5 rounded root sunk in a ring groove 13 across |
| Quarter pipe | Object_Quarter_Pipe.stl | 65.0 x 70.0 x 75.0 | 70 wide, 65 deep, curve radius 60 rising away from the robot from a 3 lip to 63, 5 deck at the back; 4 pegs 10 across, 12 long, at (+-18, +-18) under its middle, each with a 1.5 rounded root sunk in a ring groove 13 across, and a 0.5 flat on its -y side |

Fit: pegs 10.0 in holes 10.6, 0.3 of room a side. No fit test is printed first, so this size is not proven on the printer: if the pegs come out tight, sand them lightly; never force an object on.

## Printing the platform so it stays flat

The first platform warped: its corners lifted while it printed, so it came out bowed and rocked. Now:
- Print it upside down: the top face on the plate. The top then comes out as flat as the plate; the feet print last.
- It stands on three feet. Three points always sit firm, so it cannot rock even if the bottom bows a little.
- Rounded corners lift less than sharp ones.
- In Bambu Studio: 5 mm outer brim; clean the plate (dish soap and water) and add glue stick; bed 65 C; part fan off for the first 3 layers; 15 % gyroid infill, 3 walls; keep it out of draughts. Leave it on the plate until the plate has cooled.
- The objects: cube and cylinder upside down (pegs up); the 45 deg plane with its slope on the plate (its pegs point up at 45 deg, no supports); the quarter pipe lying on its -y side, with supports from the plate under its four pegs.
