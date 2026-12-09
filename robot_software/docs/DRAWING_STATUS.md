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
- **Catalog version check.** The bridge rejects jobs made for a different
  catalog; the catalog version changes whenever the saved platform pose or object
  changes. Saving a new snapshot therefore makes drawings already queued on the
  website for the old catalog fail validation on arrival. Decide whether the
  pose should be part of the catalog version.
- **Reachability per face.** `tools/check_drawing_reach.py` should pass for a
  face before it is offered on the website; the draw window enables every face
  of the mounted object.
- **Multi-part resume after a restart** and **cancel requests from the website
  during a run** are handled only by the inbox state machine; no test exercises
  them through the draw window.
- **One window.** The job window and the draw window both exist. Fold the manual
  part loader into the draw window, or retire it, after the demo.
- **Hosted service.** The website and bridge have only run locally in mock
  (roadmap rows 20-22).
