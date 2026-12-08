DRAWING PLATFORM, SHAPES AND MUG - ROBOT DESCRIPTIONS (6 Dec 2026, team B2)

One URDF per part, each with its mesh in meshes/ (keep that folder beside the files). Metres, kilograms, radians.
  drawing_platform.urdf      the platform, 120 x 120, 35 tall, four peg holes on top
  drawing_cube.urdf          cube, 60
  drawing_cylinder.urdf      cylinder, 70 across, 80 tall
  drawing_plane_45deg.urdf   45 deg plane, 70 wide, rising away from the robot to 63
  drawing_quarter_pipe.urdf  quarter pipe, radius 60, rising away from the robot to 63
  drawing_mug.urdf           the big mug, 120 across, 150 tall, open on top, handle on the back
drawing_objects.png is MuJoCo's picture of these files (the mug on the platform, the shapes beside it).

FRAMES
Each frame has x away from the robot, y to the robot's left and z up when the part faces the way it was drawn.
  drawing_platform       the middle of the platform, on the table.
  drawing_platform_top   35 mm above it: the middle of the platform's top, where a shape or the mug sits.
  each shape, the mug    the middle of its bottom face; its four pegs hang below it into the platform's holes. Seated,
                         it is exactly on drawing_platform_top, turned 0, 90, 180 or 270 deg about z.

WHERE THE PLATFORM GOES
As designed, its middle is 240 mm straight in front of the arm's turning axis: in the arm's base_link
(so101_pen_arm.urdf) drawing_platform is at xyz (0.2788353 0 -0.0024), not turned. Measure where it really is with
the two tags before relying on this. Tag 0 and tag 1 (tag36h11, 1 inch) are on the platform's face toward the robot,
x = -0.060 in drawing_platform, centres at y -0.036 and +0.036 (in our pictures tag 0 is the one on the robot's
right), 18.25 mm above the table.
To join them in one URDF, add for example:
  <joint name="drawing_platform_fixed" type="fixed">
    <origin xyz="0.2788353 0 -0.0024" rpy="0 0 0"/><parent link="base_link"/><child link="drawing_platform"/>
  </joint>
  <joint name="drawing_object_fixed" type="fixed">
    <origin xyz="0 0 0" rpy="0 0 0"/><parent link="drawing_platform_top"/><child link="drawing_cube"/>
  </joint>
Or in ROS 2:  ros2 run tf2_ros static_transform_publisher --x 0.2788353 --y 0 --z -0.0024 --frame-id base_link --child-frame-id drawing_platform

MASS (rough)
Platform 89.8 g and mug 126.7 g as Bambu Studio sliced them; the four shapes share the plastic of the print they
came off (Plate 31) by how long each takes alone: cube 47 g, cylinder 59 g, 45 deg plane 38 g, quarter pipe 39 g.
The printed parts are mostly empty inside, but the centres of mass and inertias are worked out as if they were solid:
good enough for a part that stands still, not for one that tips or is thrown. Colours only tell the parts apart (the
printed ones are black PETG).
