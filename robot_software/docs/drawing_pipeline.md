# Drawing pipeline on the Jetson (website → inbox → job window)

Status on 2026-12-06: **software done for mock; nothing has run on hardware.**
The plan and protocol are in [`website/PLAN.md`](../../website/PLAN.md); the job
format is in [`interfaces/drawing_job/`](../../interfaces/drawing_job/README.md).
The work log for this change is at the end of this file.

## What runs where

```
website ──HTTPS──▶ web_bridge ──files──▶ ~/pinchy_inbox ◀──files── job window ──▶ PlanJob / RViz / Execute
 (queue)   (outbound only,    (validate,   (job, parts,        (Load next part,      (unchanged)
            no ROS motion)     convert)     events.jsonl)       Skip, events)
```

- **The bridge never moves the arm.** It turns a drawing into ordinary local
  job files ("parts"). The operator loads each part in the job window and
  plans, checks the RViz preview and executes it exactly like any other job.
- **The job window never talks to the network.** It writes job events to the
  inbox; the bridge sends them to the website.
- **There is no remote stop.** Stop is the job window's Stop button or the e-stop.

## Operator steps (mock)

1. Edit `calibration/drawing_setup.json`: the mounted object and the patches to
   enable (see *Which patches can be enabled*). The platform pose in it is the
   **Dec 2 design pose, not measured**.
2. Write the scene and start the mock session with it:
   ```bash
   ros2 run pinchy_web_bridge drawing_scene --out ~/pinchy_inbox/drawing_scene.yaml
   ros2 launch pinchy_jobs mock_jobs.launch.py scene:=$HOME/pinchy_inbox/drawing_scene.yaml
   ```
3. Put the robot token in `~/.config/pinchy/web_bridge.token` (`chmod 600`) and
   start the bridge:
   ```bash
   ros2 run pinchy_web_bridge web_bridge --server https://<website>
   # local test server only: --server http://127.0.0.1:5000 --allow-insecure-localhost
   ```
4. In the job window, **Website drawings** lists waiting drawings. **Load next
   part** puts the next part in the window; then Plan → check RViz → Execute.
   **Skip / give up** ends the drawing. Every state change appears on the
   drawing's status page.

## Pieces

| Piece | File | What it does |
| --- | --- | --- |
| Surface mapper | `pinchy_motion/drawing_surfaces.py` | Patch `u, v` (mm) → object frame → `base_link` point and outward normal, with the real Dec 2 geometry. Setup file validation, the surface catalog, and the scene objects. |
| Converter | `pinchy_motion/drawing_jobs.py` | Nearest-neighbour stroke order (strokes are never reversed); each stroke → a `stroke` step that plans its own pen-up approach, then a straight 10 mm `pen_up` lift along the normal; dots → a 1 mm move toward the surface; long strokes cut with shared endpoints; split into parts by steps, waypoints and an estimated 90 s. Every part goes through `job_files.normalize`. |
| Validator | `pinchy_web_bridge/validate.py` | The shared JSON Schemas (byte-identical copies, checked by a test) plus the checks beyond the schema. |
| Inbox | `pinchy_web_bridge/inbox.py` | Per-job folder, append-only `events.jsonl` under a file lock, the job state machine from PLAN.md, cancel rules, the session file. |
| HTTPS client and bridge | `pinchy_web_bridge/client.py`, `bridge.py` | The five robot endpoints; no redirects; HTTP only to this computer with a flag; token file must be `600`; backoff 1 → 60 s; re-delivered jobs are acked again, never converted twice. |
| Scene | `pinchy_motion/scene_geometry.py` (`type: mesh`), `pinchy_web_bridge/scene.py` | STL meshes from `package://` resources; the platform and the mounted object at the setup pose. |
| Job window row | `pinchy_jobs/inbox_panel.py` (+ six hook lines in `panel.py`) | Load next part / Skip; reports planning, plan_failed, executing, stopped, part done, completed. Attaches only to an inbox the bridge created, so tests and offline windows write nothing. |
| Reach check | `tools/check_drawing_reach.py` | Offline IK over a grid on every patch at the setup pose. |
| Job step cap | `pinchy_motion/job_files.py` | `MAX_STEPS` 16 → 64. Waypoint, sample/duration and planning-time limits unchanged. |

## Which patches can be enabled

`tools/check_drawing_reach.py`, design pose, 5 mm stand-off, 5 × 5 grid, pen
pointing into the surface ([report](validation/drawing_pipeline_2026_12_06/reach_design_pose.json)).
IK only: no collisions, no whole strokes.

| Patch | Solved | Min joint reserve | Verdict |
| --- | --- | --- | --- |
| `plane_45_deg.slope` | 25/25 | 0.8° (pen_pitch) | candidate |
| `cube.front` | 0/25 | – | **not reachable**: the pen would point horizontally away from the robot 3–5 cm above the platform |
| `cube.top` | 25/25 | 5.1° | candidate |
| `cylinder.side` | 17/25 | 3.0° | **partly reachable**: keep disabled, or shrink the patch |
| `cylinder.top` | 25/25 | 0.0° (pen_pitch) | candidate |
| `quarter_pipe.curve` | 25/25 | 0.0° (pen_pitch, wrist_flex) | candidate |

The low reserves are pen_pitch near 0°, which is 0.7° above its −0.7° stop:
the same margin the Nov 24 dry runs accepted. Only patches of the mounted
object can be enabled, so the setup enables one object's patches at a time.
**Rerun the check after the platform is measured.**

## Known limits

- **Placement is not measured.** x, y and yaw are the Dec 2 design values; z is
  the measured table plane + 35 mm. The catalog, every part's notes and the job
  window say so. Measure before any hardware run (PLAN.md adjustment 7).
- **Air drawing only.** Every catalog patch has `contact_qualified: false`;
  contact-tagged paths stay mock-only in the motion server.
- **Hosting:** Vercel with Neon Postgres for the demo (website/README.md,
  *Host on Vercel*); not deployed yet. The bridge works with any HTTPS URL.
- The part time estimate is conservative and approximate; the planner's own
  3000-sample / 120 s check is the real limit, and a part over it is rejected
  whole at Plan.
- The e-stop is not wired (PLAN.md section 5).

## Work log, 2026-12-06

All in mock or offline. **No motor, PWM or hardware command was sent.**

| What | Result | Evidence |
| --- | --- | --- |
| Mapper vs the meshes | All six patches land on `Object_*.stl` within 0.01 mm, with the normal within 1.5° (faceted curves) | `tools/test_drawing_pipeline.py` |
| Pipeline unit tests | 28 pass: setup, catalog, converter, validator, inbox, bridge (fake server: lost/late acks, refused events, cancel, backoff), HTTPS client (token header, no redirects), token file permissions, scene meshes | `tools/test_drawing_pipeline.py` |
| Job window | 11 pass (9 existing + 2 new for the Website drawings row) | `tools/test_job_panel.py` |
| Step cap 16 → 64 | `test_job_files`, `test_job_operations`, `test_job_panel` pass; a 64-step job is accepted, 68 refused | `tools/test_job_files.py` |
| Scene meshes | Existing `test_scene_geometry` still passes (5) | full run |
| Reach check | Slope, `cube.top`, `cylinder.top`, quarter pipe: 25/25; `cylinder.side` 17/25; `cube.front` 0/25 | `validation/drawing_pipeline_2026_12_06/reach_design_pose.json` |
| Example drawing (4 strokes) planned with the platform and 45° object in the scene | 8 steps, 25.2 s trajectory, planned in 44 s, min reserve 3.0° (pen_pitch); **executed in mock**: controller completed all operations | `validation/drawing_pipeline_2026_12_06/example_part_plan.json` |
| Larger drawing (24 strokes) | Split into 3 parts (11, 10, 3 strokes). Part 1: 22 steps, **56.9 s** trajectory (estimate 89 s; limit 120 s), planned in 338 s (budget 900 s), min reserve 1.04° (pen_pitch) | `validation/drawing_pipeline_2026_12_06/stress_24_strokes.drawing_job.json` |
| **M9, mock end to end** with the website's code on 127.0.0.1 | Submitted → delivered → received → converted → awaiting_operator → planning → executing → **completed**, every state on the website's status timeline | `validation/drawing_pipeline_2026_12_06/m9_mock_end_to_end.txt` (`tools/drawing_mock_e2e.py`) |
| Real bridge ↔ real website | Catalog upload accepted; heartbeat; the website-built job passed the Jetson's independent validator | same run |

Changes made along the way:

- The converter's approach allowance went from 4 s to 2 s after the example's
  planned approaches took 0.4–1.3 s. The estimate is still about 1.5× the
  planned time (89 s vs 57 s on the 24-stroke part).
- The bridge acks before converting, and sends a job's events only after the
  server accepts its ack. A sweep converts any job left unconverted. Without
  this, a lost ack reply left the job unconverted, and a late ack lost its events.
- The website stores an events batch all or nothing. On a 409, the bridge
  resends the events before the refused one and skips only that one.
- The job window attaches only to an inbox that already exists, so test and
  offline windows never write a session file.


Clean-up, 6 Dec evening (from a review; behaviour checked against the old code
on 360 random conversions and 40 randomized bridge runs against a flaky server):

- The bridge converts in one place (`convert_pending`, after each poll), sends
  each job's events without a folder indirection, and sleeps on a
  `threading.Event`, so SIGINT/SIGTERM stop it at once.
- The inbox uses `itertools.pairwise` for finished parts, `received_jobs()` for
  the open list, and `shutil.rmtree` for a failed store.
- Fixed three crash paths: a garbled HTTP reply (`http.client` errors) is now
  retried like a network error; a reply that isn't a JSON object is refused;
  a malformed `cancel_job_ids` is ignored; and the job window's Skip can no
  longer close the window on an inbox error.
- `drawing_job` v1 lost `tool`, `frame`, `units` and `processing` (unused).
- Tests: drawing pipeline 31, job window 11.

Corner stops, 7 Dec:

- A visitor's 28 mm scribble failed to plan: a stroke is one constant-speed
  curve (6 mm/s), and its sharp zigzags needed more joint acceleration than
  allowed. The converter now cuts a stroke wherever it turns more than 45°.
  The pieces share the corner point and follow each other with no lift or
  re-approach, so the pen stops at each corner and sets off again. Every point
  is kept. Gentle curves stay one stroke, and a part never ends mid-corner.
- That scribble now converts to 6 pieces, plans in 26 s (11.5 s trajectory) and
  executes in mock. Tests: drawing pipeline 34.

Movable, perspective-warped paper, 8 Dec (website studio + patch sizes):

- The studio canvas is square, and the paper is 50 mm tall on the surface. It is
  warped for one viewing spot (in front, 35° up, 500 mm from the face centre;
  `EYE` in `website/public/anamorphic.js`), so from there the drawing looks flat.
  The browser sends the warped (u, v) strokes; the Jetson code is unchanged
  apart from the patch sizes.
- Visitors drag the paper in the 3D preview: its centre moves up to 20% of the
  object's front width/height each way, and the paper never crosses a sharp edge.
- Front patches grew to cover that area (the face minus 2 mm at sharp edges):
  slope 66 × 80, cube front 56 × 56, cylinder side 80 × 76 (about ±65° around),
  quarter pipe 66 × 90 mm. `anamorphic.js` must match `drawing_surfaces.py`
  (checked to 1e-12 mm on 8 Dec). **Reach over the larger patches is unchecked:**
  rerun `tools/check_drawing_reach.py`; points out of reach fail at Plan.
- The bridge must be restarted to upload the new catalog; until then the studio
  says the robot hasn't loaded the new paper sizes.
