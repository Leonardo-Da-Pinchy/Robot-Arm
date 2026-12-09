# Platform setup (`platform_setup`)

Terminal tool for drawing on an object mounted on the platform. It sends no motion.

    platform_setup

1. Reads the camera-tracked platform pose for about two seconds and shows the
   median position, yaw and jitter. You can keep the saved pose instead.
2. Asks which object is mounted (cube, cylinder, 45-degree plane, quarter pipe)
   and its seating yaw (0/90/180/270).
3. Saves both to `calibration/drawing_setup.json` (previous file copied to
   `calibration/backups/`) and calls `/pinchy_motion/apply_drawing_setup`, which
   adds the platform and object meshes to the shared planning scene.
4. Makes example strokes: pick a face, then a shape (line, circle, zigzag,
   square) or a file of `u, v` points in millimetres. The points are mapped onto
   the face with `drawing_surfaces.surface_point` and written as an ordinary
   point set to `~/pinchy_inbox/object_strokes/`, traced pen-up 5 mm off the
   surface. Plan it with `ros2 run pinchy_motion pose path <file>` or the panel.

## The platform does not move after capture

The saved pose is a snapshot. The scene objects are fixed in `base_link`; nothing
follows the camera afterwards (the tracker keeps publishing for inspection only).
If the platform is moved, run `platform_setup` again. While
`calibration/drawing_scene_active.json` exists the motion server shows the saved
platform and object again at startup; "remove platform from scene" in the tool
deletes it and calls `/pinchy_motion/clear_drawing_setup`.

## Caveats

- The camera pose is saved as unverified: camera placement and the tag layout
  are not marked verified. The tool assumes the tag-layout frame and the drawing
  setup's platform frame coincide; use the seating yaw if the object appears
  turned in RViz.
- Strokes are pen-up traces, not contact drawing.
- With the platform in the scene, tabletop paths that pass through it (the
  100 mm tabletop circle does) are rejected as collisions. Remove it first.
- Point files: a JSON list `[[u, v], ...]`, `{"points_mm": [...]}`, or text
  lines `u, v`. Points outside the face are refused.
