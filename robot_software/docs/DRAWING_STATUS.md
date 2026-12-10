# Drawing from the website: where we are

Written December 9, 2026 (demo week). This is the working status page for
"pick a website drawing and have the arm draw it". The numbered final-product
task list stays in [implementation_roadmap.md](implementation_roadmap.md)
(rows 16, 18a and 22 cover this work); this page is the detail behind them.

## How the pieces fit

| Piece | Where | What it does |
|---|---|---|
| Website | `website/` | Visitor draws on an object face and submits a drawing job. |
| Web bridge | `src/pinchy_web_bridge` (`web_bridge`) | Outbound HTTPS only. Uploads the surface catalog, receives jobs, validates them and stores them in the inbox. Never touches ROS. |
| Inbox | `~/pinchy_inbox/JOB_ID/` | One folder per drawing: the job as received, converted parts, and an append-only event log that is the job's state. |
| Converter | `pinchy_motion/drawing_jobs.py`, `drawing_surfaces.py` | Maps face coordinates (u, v in mm) onto the mounted object at the saved platform pose and writes ordinary job parts: strokes and lifts only. |
| Motion server | `pinchy_motion/server.py` | The only planner/executor. `/pinchy_motion/plan_job`, `/pinchy_motion/execute_plan`, and now `/pinchy_motion/apply_drawing_setup` and `/clear_drawing_setup` for the platform and object in the scene. |
| Job window | `pinchy_jobs/panel.py` (`job`) | The older general job editor. Its "Website drawings" row loads one part at a time for manual Plan then Execute. Still works. |
| **Draw window** | `pinchy_jobs/draw_runner.py` (`draw`) | New. Lists every inbox drawing with its state, shows the needed object, and draws the whole thing. |
| Platform column | `pinchy_motion/platform_box.py` | Camera snapshot of the platform, object and seating choice, example strokes. Shown in the pose panel and in the draw window. |

There are two job formats on purpose: the website's `drawing_job` (face
coordinates, no robot knowledge) and the local job file (base-frame point sets).
The converter is the only bridge between them.

## Using the draw window

Start the arm as usual, then in a robot terminal:

    draw

1. The table lists every drawing in the inbox, newest first, with its state
   (waiting, drawn, plan failed, stopped, cancelled, ...).
2. Selecting a drawing selects its object in the Platform column. If the camera
   sees the platform, press "Use camera position" to take a snapshot.
3. "Plan first part only (preview)" plans and shows the path in RViz; nothing moves.
4. Tick the confirmation box and press "Plan and draw whole drawing". It saves
   the object choice, shows platform and object in the scene, converts the
   drawing with that snapshot, then plans and executes each part in turn.
5. "Stop / hold" stops the arm. A stopped or failed drawing stays in the list
   and can be drawn again; it continues from the first part not yet drawn.

A drawing that is waiting, plan-failed or stopped reports its progress to the
website. A drawing already drawn, skipped or cancelled can still be drawn, as a
local re-run that reports nothing.

The platform is assumed not to move after its position is saved. Nothing follows
the camera during planning or drawing.

## Working now

- Inbox listing with states, object auto-selection, whole-drawing run with
  per-part plan then execute, stop, give up, website state events.
- Platform and object shown in the shared planning scene from a saved snapshot,
  restored at startup while `calibration/drawing_scene_active.json` exists.
- Camera snapshot of the platform pose into `calibration/drawing_setup.json`.
- Example strokes on any face (line, circle, zigzag, square, or a points file).
- Unit tests: `tools/test_draw_runner.py`, `tools/test_platform_setup.py`,
  `tools/test_drawing_pipeline.py`.

## Not yet verified on the robot

Everything in the list above was built and unit-tested on December 8-9 with the
real stack busy, so none of the following has been seen working end to end:

- The draw window against the live motion server (mock or real).
- `/pinchy_motion/apply_drawing_setup` adding the meshes to the live scene.
- The camera snapshot: the tag-layout frame and the drawing setup's platform
  frame are assumed to coincide. If the object looks turned in RViz, change the
  seating angle and note it here.
- Whether drawings on the 45 degree plane plan reliably. One earlier website job
  failed planning with "Requested contact speed exceeds joint timing limits".

## To do later

- **Pen pickup and return.** Not generated for website drawings. The pen must
  already be held. Pickup has its own open issues: holder points for markers 1
  and 3 still hand-taught, and the grip can trap load on the pressure sensor
  (see [pickup_teaching.md](pickup_teaching.md)).
- **Contact drawing on objects.** Drawings are pen-up traces 5 mm off the
  surface. Automatic pressure control exists only for the horizontal tabletop
  ([tabletop_force_testing.md](tabletop_force_testing.md)); it needs a version
  that works along an arbitrary surface normal, and the pen must not slip in the
  gripper.
- **Measured placement.** Camera placement and tag layout are not marked
  verified, the table height in the model is currently a travel allowance and
  not a measurement, and commanded versus encoder tip position differs by up to
  about 10 mm. Marks will not land accurately until these are measured.
- **Reachability per face.** Every face is now offered on the website (December 10
  below); `tools/check_drawing_reach.py` is the check that a face's area is reachable.
- **Multi-part resume after a restart** and **cancel requests from the website
  during a run** are handled only by the inbox state machine; no test exercises
  them through the draw window.
- **One window.** The job window and the draw window both exist. Fold the manual
  part loader into the draw window, or retire it, after the demo.
- **Hosted service.** The website and bridge have only run locally in mock
  (roadmap rows 20-22).

## December 9: touch-and-pressure drawing on object faces

- Draw window **Pen** selector: *Touch and pressure* (default) plans every stroke
  3 mm off the face with automatic pressure; *Air* traces 5 mm off. A **Drag tilt**
  box (0–15°) leans the pen back against the stroke direction; pressure still pushes
  along the face's outward normal, not the pen axis.
- Pressure planning now uses the face normal (`force_control.Surface`): grid
  offsets, planarity (≤1 mm), pen angle (≤16° from the normal), surface speed
  (tangential part only) and the pen-vs-object contact check. The controller may
  seek 4 mm past the modeled face; the pen alone may enter only that object, ≤5.5 mm.
  Object-face depth is judged from the tip pose (mesh contact points are unreliable);
  this relies on the face being convex (verified for the 45° plane mesh).
- Grid rows keep the nominal pen twist (`full` IK, free twist only as fallback);
  the free twist made the tip speed wobble at deep offsets.
- Built-in examples (line, circle, zigzag, square) appear in the window for the
  mounted object; they are local runs and report nothing to the website.
- Older inbox drawings made for a 50×50 mm face now run if every point fits the
  current face.
- Window robustness: no blocking calls; a run ends with a message if the motion
  server is silent for 5 s; **Lift pen clear** backs the pen 20 mm along its axis.
- Mock planning (Dec 9, no tilt): line, circle and square plan. **Known failure:**
  zigzag (pre-fix contact check; not re-tested). Drag tilt not yet tested on the plane.
- Debug aid: `PINCHY_CORRIDOR_DUMP=<dir>` on the motion server saves per-level
  corridor surface speeds when planning pressure strokes.
- Draw window opens the shared planning RViz view (same layout and model parameters
  as `planning_stack.py`, display only) when no RViz is running; **Open RViz** reopens it.
- Selecting a drawing puts its object on the holder in the scene straight away.
- **Follow the camera** (default on): while idle, the scene object moves to the
  camera-tracked platform pose when it moved ≥2 mm or turned ≥1.5° with steady
  tracking (≤3 mm / 3° spread); each move is saved to `drawing_setup.json`. Pressing
  Plan/Draw takes the latest pose, then the scene stays frozen until the run ends.
- Draw window platform column is compact: Capture current placement, Object,
  Seating, Save and show (the pose panel keeps the full column). Each drawing row has
  a **View** button that opens the drawing on its face outline, in drawing order.
- Reach failures in the window now quote the scene's platform placement.
- Dec 9 03:05 hardware attempt: the camera placed the platform at x 405, y −14 mm,
  turned 99° (tags 16, 17, steady), versus the design pose x 279, y 0, 0°. The
  example line then failed with "no alternative start IK found" (it plans at the
  design pose on the mock). Open: confirm the physical placement / camera yaw.
- **Face-corner pen touch-off** (`fine_teach` → `f`): touch the pen tip to the four
  physical corners of the mounted object's flat face (from the mesh; the slope is
  70 × 84.9 mm around the 66 × 80 mm drawing area). A level rigid fit (x, y, z, yaw)
  moves the platform so modeled corners meet the touched ones, using commanded joints
  through the planner's FK, so camera-to-arm and local kinematic error are absorbed.
  Saves `drawing_setup.json`, applies the scene, and keeps the camera pose seen at that
  moment in `calibration/platform_touch_off.json`; Capture current placement and
  Follow the camera then apply the same offset (in the platform frame). Tested with a
  scripted arm (recovers a planted 5 mm / 1.5° error exactly); not yet on hardware.
- Dec 9 hardware attempt on the slope (0° tilt): stick-slip swoops ("pen sticks,
  then the tip shoots over"), and the drawing landed low on the page.
- Dec 9 night: skipping on the slope traced to surface error (touched corners ±5 mm
  off the 45° face along its normal), a hold point on the sensor's steep first 1–2 mm,
  slow correction and stuck in-air readings. Pressure presses 1.5 mm into the spring
  block after touch and recovers from false "in air" readings; draw window has a
  **Press** box. Mock and offline checks pass; not yet on hardware. The face stays the
  45° model centred on the touched corners (owner decision; a 4.7° tilt fit was tried
  overnight and undone). Use drag tilt 0° for the smiley. Details: [force_control_spring_plateau.md](force_control_spring_plateau.md).

## December 10: every object sendable, big mug added

- **The website can send to every object.** The bridge's catalog offers every face,
  whatever is mounted; the operator mounts the object when drawing it (the draw window
  switches to it). The catalog version now covers only the faces, so moving the
  platform, following the camera or changing the mounted object no longer turns away
  drawings sent for the previous version.
- **Big mug (`mug.side`).** The Dec 8 mug (`meshes/2026_12_08_objects/Object_Mug.stl`,
  Ø120 straight wall, 150 tall, handle at the back) is now a drawing object: a front
  area 110 mm around (±52°) by 140 mm (z 5–145), its scene mesh, and the draw window's
  object list. The face lands on the mesh within the existing test's tolerance.
- **Cylinder side narrowed to 70 × 76 mm** (±57°, was 80 mm / ±65°). Reach check at the
  saved placement (IK only, no collisions, 9 × 9 grid): the pen reached ±59° but not 62°
  to the robot's right. The mug reached all of ±52° but not ±57°. The 45° plane, cube
  front, quarter pipe and mug fronts reach fully; many points sit at 0° pen-pitch reserve.
- The website must send the same areas (`website/public/anamorphic.js`). Restart the
  web bridge so it uploads the new catalog.

