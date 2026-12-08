# Web server → Jetson → robot: architecture and development plan

Goal: someone opens the website, picks an object and a face, draws on a canvas
shaped like that face, and submits. The Jetson fetches the drawing, maps it onto
the object and puts it in the operator's inbox. The operator runs it, and the
arm traces it with the pen.

The data passed along is the [drawing job format v1](../interfaces/drawing_job/README.md).
Its one rule: **the server says what to draw, the Jetson decides how the arm
moves.**

**There are no user accounts.** Anyone who has the site's address can draw and
submit. The only gate is the operator at the robot, who sees every job before
it is planned and can run it or skip it. The single credential in the system is
the **robot token** (section 3): it stops strangers from pretending to be the
robot, and is not a login for people.

## 0. Where we are (6 Dec): what we can do today, what needs adjusting

### Done on 6 Dec (software, mock only)

| Item | Status | Log |
| --- | --- | --- |
| M1–M7 web server | ✅ Built; 180 tests pass; run locally on 127.0.0.1 | [`LOG.md`](LOG.md) |
| J1 bridge, J2 mapper and setup, J3 converter, J4 job window row, J5 scene | ✅ Built and tested | [`drawing_pipeline.md`](../robot_software/docs/drawing_pipeline.md) |
| M9 end to end | ✅ In mock: website → bridge → plan → mock execute → *completed* on the status page | same |
| Adjustment 2: step cap | ✅ 16 → 64 | same |
| Adjustment 4: real geometry | ✅ New mapper, checked against every object mesh | same |
| Adjustment 5: reach per patch | ✅ Slope, cube top, cylinder top, quarter pipe reachable at the design pose; cylinder side partly; cube front not | same |
| Adjustment 6: canvas | ✅ Patch-shaped, posts JSON (SVG preview and download removed on 6 Dec: not needed) | [`LOG.md`](LOG.md) |
| Adjustment 1: hosting (M0, M8) | ✅ Vercel + Neon Postgres for the demo week; config written, not deployed yet | [`README.md`](README.md#host-on-vercel), [`LOG.md`](LOG.md) |
| Adjustment 7: measure the placement | ⏳ Physical work; the design pose is flagged unverified everywhere | — |
| Physical work below | ⏳ Not started | — |

### ✅ Can do today, with no hardware and no open decisions

| Area | Work | Milestones |
| --- | --- | --- |
| **Web server** | Everything except public hosting: restructure, format library, catalog and selection screen, patch-shaped canvas, processing and status page, request limits, robot API with a fake robot. It can run on a laptop on the lab network today. | M1–M7 |
| **Jetson** | The web bridge, the surface mapper for the 45° slope (its geometry is checked against the mesh), the converter, the inbox in the job window, and the object in the planning scene. All in the mock session. | J1–J5 |
| **Together** | The whole pipeline in the mock session: draw on the website, the job reaches the Jetson, the operator runs it, and RViz shows the arm tracing it in the air. | M9 |

### ⚠️ Needs adjusting first

| # | What | Why | Fix | Blocks |
| --- | --- | --- | --- | --- |
| 1 | **Hosting** | Vercel's serverless Python can't keep a SQLite file. | ✅ Decided: Vercel, with Neon Postgres when `DATABASE_URL` is set; SQLite stays for local use. | M8, public site only |
| 2 | **Job step cap: 16** (`job_files.py`) | Every stroke needs a pen-up move after it, so 16 steps is only about 8 strokes per part. | Raise to about 64. It's only a format check; add tests. | Fewer parts per drawing; not a blocker |
| 3 | **120 s / 3,000 samples per job** | It's what planning and execution are tested at. | Keep it. The converter splits drawings into parts. Raise it only after benchmarking. | Nothing; parts handle it |
| 4 | **Existing surface helpers use made-up shapes** (`nominal_paths.py`: 40 mm cylinder, R100 pipe) | The real objects are a 35 mm cylinder and an R60 pipe. | The new mapper uses the real geometry from the spec. Don't reuse `surface_pose`. | J2, J6 |
| 5 | **Patch sizes (50 × 50 mm) are guesses** | Only 2-inch dry runs have been checked. A 50 mm wrap on the cylinder is 82° of its circumference, and the top faces need the pen pointing straight down. | Check each patch's reach in the mock session before enabling it; shrink it if needed. Only the slope is enabled to start. | J6 |
| 6 | **Today's canvas** | Fixed 600 × 400 px, and it posts SVG. | Canvas shaped like the patch, posting JSON. No SVG. | M4 |
| 7 | **Object placement** | The platform's design pose (240 mm in front of the turning axis) isn't measured, and the new tag layout is pending. | Use the design pose, flagged unverified, for mock work. Measure it on the real setup before hardware runs. | Real-arm runs |

### 🔧 Physical work before the real arm draws

| What | Why |
| --- | --- |
| **Wire and test the e-stop** | Anyone with the link can queue a drawing. The operator is the gate, and the e-stop is the backstop. |
| **Qualify pen contact** | Contact is disabled on hardware. That needs the real nib position and pressure from the force sensor. Until then, everything draws in the air. |
| **Measure the V4 hand** | Its nib position and mass are unmeasured, and its rods clear the rack by only 2.3 mm at hole 3. |
| **Jetson plate** | It isn't in the collision model. Keep the arm away from it (`shoulder_lift` beyond about −75°), and calibrate with it off. |

## 1. System boundaries

Arrows point the way requests go. Every link between the web server and the
Jetson is **started by the Jetson** over outbound HTTPS. The server never
connects to the lab.

```mermaid
flowchart LR
  subgraph USER["Browser, no login"]
    direction TB
    U1["Object and face selection screen"]
    U2["Canvas sized to the patch, mm grid,<br/>undo, clear, size budget"]
    U3["Job status page, private link,<br/>cancel before it runs"]
  end

  subgraph WEB["Web server, outside host (Flask)"]
    direction TB
    W1["Request limits<br/>per-IP rate limit, queue cap, 1 MB bodies"]
    W2["Catalog service<br/>robot-uploaded surface catalog,<br/>robot online status"]
    W3["Drawing processor<br/>px to mm, clip, simplify,<br/>split long strokes, stats"]
    W4["Job builder and validator<br/>drawing_job v1, content hash"]
    W5[("Job store<br/>jobs, events, catalog, robot")]
    W6["Cancel by private link"]
    W7["Robot API /api/robot/v1<br/>robot token, leases, idempotent events"]
  end

  subgraph JET["Jetson Orin Nano, in the lab behind NAT"]
    direction TB
    subgraph BRIDGE["pinchy_web_bridge (new, no motion access)"]
      direction TB
      J1["Heartbeat and catalog upload"]
      J2["Job poller and lease ack"]
      J3["drawing_job validator<br/>same schema as the server"]
      J4[("Inbox spool<br/>received jobs, read-only")]
      J5["Event reporter"]
    end
    subgraph CONV["Drawing converter (new)"]
      direction TB
      C1["Placement resolver<br/>mounted object, seating yaw, platform pose"]
      C2["Surface mapper<br/>patch u,v to base_link xyz and normal"]
      C3["Stroke ordering and pen-up moves"]
      C4["Splitter into parts<br/>16 steps, 512 points, 120 s each"]
      C5["job_files.normalize (existing)"]
    end
    subgraph ROS["Existing ROS 2 stack"]
      direction TB
      R1["Job window: operator<br/>run or skip, Plan, RViz preview, Execute, Stop"]
      R2["MotionServer<br/>PlanJob, ExecutePlan, IK, collision, timing"]
      R3["MoveIt, V4 robot model, planning scene"]
      R4["Force monitor"]
      R5["Grabber server"]
      R6["Platform tracker, AprilTag"]
      R7["ros2_control hardware adapter"]
    end
  end

  subgraph BOT["Robot hardware"]
    direction TB
    H1["6 x STS3215 servos, URT-2 bus"]
    H2["FS90 grabber servo, PWM"]
    H3["Force sensor and ADS1115"]
    H4["RealSense D455"]
    H5["V4 hand and Sharpie,<br/>platform and objects"]
    H6["E-stop cutting motor power<br/>(not wired yet)"]
  end

  U1 -->|"HTTPS"| W1
  U2 --> W1
  U3 --> W1
  W1 --> W2
  W1 --> W3
  W1 --> W6
  W1 -->|"status reads"| W5
  W3 --> W4
  W4 --> W5
  W6 --> W5
  W2 --> W5
  W7 --> W5

  J1 -->|"PUT catalog, POST heartbeat"| W7
  J2 -->|"GET jobs/next, POST ack"| W7
  J5 -->|"POST events"| W7

  J2 --> J3
  J3 --> J4
  J4 --> C1
  C1 --> C2
  C2 --> C3
  C3 --> C4
  C4 --> C5
  C5 -->|"job part files"| R1
  R1 --> R2
  R2 --> R3
  R2 --> R5
  R4 --> R2
  R6 -.->|"later: measured platform pose"| C1
  R1 -.->|"run, skip, plan and run status"| J5
  R2 -.->|"status topics"| J5

  R7 --> H1
  R5 --> H2
  H3 --> R4
  H4 --> R6
  H6 -.->|"cuts power to"| H1
```

### What each zone may and may not do

| Zone | Owns | Must never |
| --- | --- | --- |
| **Browser** | Collecting pointer strokes, showing status. | Be trusted. The server re-checks everything it sends. |
| **Web server** | The catalog it was given, turning canvas input into `drawing_job` files, the job queue and history, request limits, the robot API. | Store anything about who drew (no accounts, no names, and IP addresses only in short-lived rate-limit counters). Hold robot coordinates, speeds, contact flags or joint values. Connect to the Jetson, or have any way to start or stop motion. |
| **Jetson bridge** | The robot token, polling, validating jobs, the inbox, reporting status. | Plan, execute or command hardware. It only writes job files to the inbox and reads status. |
| **Converter** | Where the object is, 2D to 3D mapping, pen-up moves, splitting into parts. | Execute anything. Its output is ordinary local job files that go through the existing checks. |
| **ROS stack and operator** | Deciding whether each job runs at all (**run or skip**), planning, collision checks, the RViz preview, the **Execute** decision, Stop. | Run a job without the operator choosing it and pressing Execute. |
| **Robot hardware** | Motion, gripping, sensing. Physical stop by cutting motor power. | Depend on the network to be stopped safely. |

## 2. Web server functions

| Function | Notes |
| --- | --- |
| **Request limits** | No login, so limits take its place: a per-IP submit limit (about 10 jobs an hour), a cap on waiting jobs (about 20; new submissions are refused while the queue is full), a 1 MB request limit, and strict input checks. |
| **Catalog service** | Stores the catalog the robot last uploaded. The selection screen shows only `enabled` patches, labels unqualified ones as *air drawing*, and shows the robot as online or offline from its heartbeat. |
| **Selection screen** | Cards per object, then per face, each with the face's size and a preview picture. |
| **Canvas page** | Canvas with the patch's aspect ratio, a mm grid and a border. Undo and clear. A live budget meter for points and drawn length. Posts the raw pointer strokes as JSON. |
| **Drawing processor** | Pure functions, unit-tested: check the canvas aspect matches the patch; px → mm (`u = (x/w − ½)·width`, `v = (½ − y/h)·height`); clamp to the patch; simplify (Ramer–Douglas–Peucker, 0.3 mm); enforce 0.2 mm point spacing; round to 0.01 mm; turn taps into dots; split strokes over 80 points; compute stats; enforce the limits. |
| **Job builder and validator** | Assigns `job_id`, builds `drawing_job` v1, validates it with the shared JSON Schema plus the extra checks, adds `content_sha256`. Jobs are immutable once built. |
| **Job store** | Tables: `jobs` (JSON, state, timestamps, a hash of the cancel secret), `job_events`, `robot` (token hash, last heartbeat, catalog), `leases`. No user table. |
| **Status page and cancel link** | Submitting returns a private link, `/jobs/ID?key=SECRET`. It shows the job's event timeline, polled every 3 s: queued, delivered, converted into *n* parts, part *k* planning or executing, completed or skipped. It has a **Cancel** button that works until the job starts running. Whoever has the link can cancel; nobody else can. |
| **Robot API** | Section 3. |
| **Ops** | Config from environment variables, structured logs, a `/healthz` endpoint, database backups, an admin CLI for the robot token (`flask robot create-token`). |

### Why the server processes JSON strokes, not SVG

The browser already has the strokes as point lists, so sending them as JSON is
the simplest and safest input:

- **Nothing to parse.** Untrusted XML needs a hardened parser, such as
  `defusedxml`, against entity attacks.
- **No arbitrary SVG.** A real SVG file can contain paths, curves and
  transforms that would all have to be flattened.

The site shows drawings as small inline pictures drawn from the JSON; it has no
SVG preview, download or endpoint (removed on 6 Dec). **Uploading an SVG file** could be added later. It would need a
strict parser that flattens paths into points, and it would produce the same
`drawing_job`.

Suggested layout:

```text
website/
  app/__init__.py       create_app(), config
  app/db.py             schema and migrations (SQLite; Postgres if hosted serverless)
  app/limits.py         per-IP rate limit, queue cap
  app/catalog.py        catalog storage, selection screen
  app/drawing.py        canvas input -> mm strokes (pure functions)
  app/jobs.py           drawing_job builder/validator, state machine, cancel link
  app/robot_api.py      /api/robot/v1 and the robot-token CLI
  templates/  static/   pages and canvas code
  tests/                unit, API and end-to-end tests with a fake robot
  tools/fake_robot.py   stands in for the Jetson bridge during development
```

## 3. Protocol: web server ↔ Jetson

- HTTPS only. JSON bodies, UTF-8.
- Every request carries `Authorization: Bearer <robot token>`. This is the one
  credential in the system. Without it, anyone could:
  - take queued jobs, so they never reach the robot;
  - post fake progress to the status pages;
  - upload a bogus catalog.

  The server stores only a hash of the token. The Jetson keeps it in
  `~/.config/pinchy/web_bridge.token`, readable only by its owner.
- **Plain short polling**, so it works through campus NAT and on serverless hosts.

| Request | Body | Response | When |
| --- | --- | --- | --- |
| `PUT /api/robot/v1/catalog` | `surface_catalog` v1 | `204`, or `422` with errors | At start-up and whenever the setup changes |
| `POST /api/robot/v1/heartbeat` | `robot_id`, `sent_at`, `bridge_version`, `accepts: {"drawing_job": [1]}`, `catalog_version`, `session` (`offline`, `mock` or `hardware`), `contact_enabled`, `active_job_id`, `inbox_count` | `200 {server_time, cancel_job_ids}` | Every 10 s. Shown offline after 30 s without one. |
| `GET /api/robot/v1/jobs/next` | none | `200 {lease_id, lease_expires_at, job}`, or `204` when there is none | Every 5 s while idle |
| `POST /api/robot/v1/jobs/ID/ack` | `lease_id`, `result` (`received` or `rejected`), `reason` | `204`, or `409` if the lease has expired | Right after validating a delivered job |
| `POST /api/robot/v1/jobs/ID/events` | `events: [{seq, at, state, detail, part, parts, progress}]` | `204`, or `409` for a state change that isn't allowed | On every state change. Sent in batches. |

**Delivery is at least once.** A delivered job has a 60 s lease. If the ack is
lost, the lease expires and the job is offered again. The Jetson keys its inbox
on `job_id`, so a repeat is acked again and not converted twice.

**Events are idempotent.** `seq` counts from 1 per job, and the server ignores
a `seq` it already has. Detail text is at most 300 characters and contains no
file paths.

**Retries:** on network errors or `5xx`, back off at 1, 2, 4 … 60 s. The Jetson
never acts on anything in an error response.

**Cancel:** a cancel from the status-page link only affects work that hasn't
started. The heartbeat response lists cancelled jobs. The Jetson drops them from
the inbox, or shows a notice to the operator if a part is already running.
**There is no remote stop.** Stopping motion is local: the job window's Stop
button, or the e-stop.

```mermaid
sequenceDiagram
  autonumber
  actor D as Visitor
  participant W as Web server
  participant B as Jetson bridge
  participant C as Converter
  actor O as Operator at the robot
  participant M as MotionServer and robot

  B->>W: PUT /api/robot/v1/catalog
  loop every 10 s
    B->>W: POST /api/robot/v1/heartbeat
    W-->>B: server_time, cancel_job_ids
  end
  D->>W: choose object and face, draw, submit
  W->>W: limits, process, validate, store as queued
  W-->>D: private status link
  loop every 5 s while idle
    B->>W: GET /api/robot/v1/jobs/next
    W-->>B: 204, or 200 with job and lease
  end
  B->>B: schema, hash, catalog version, limits
  B->>W: POST /jobs/ID/ack received or rejected
  B->>C: job from the inbox
  C-->>B: parts 1..n, or a conversion error
  B->>W: POST /jobs/ID/events converted, awaiting_operator
  O->>M: run or skip, then Plan, check RViz, Execute
  M-->>B: planning, executing, part_done
  B->>W: POST /jobs/ID/events
  W-->>D: status page shows progress
```

### Job states

The server owns `queued` and `delivered`. After that, every state comes from an
event sent by the Jetson.

```mermaid
stateDiagram-v2
  [*] --> queued: submit
  queued --> cancelled: cancel link
  queued --> delivered: Jetson takes a lease
  delivered --> queued: lease expires after 60 s
  delivered --> rejected: Jetson validation fails
  delivered --> received: ack
  received --> rejected: conversion fails
  received --> converted
  converted --> awaiting_operator
  awaiting_operator --> cancelled: cancel link, before planning
  awaiting_operator --> skipped: operator skips
  awaiting_operator --> planning: operator presses Plan
  planning --> plan_failed
  plan_failed --> awaiting_operator: operator retries
  plan_failed --> failed: operator gives up
  planning --> executing: operator presses Execute
  executing --> awaiting_operator: part done, more parts left
  executing --> completed: last part done
  executing --> stopped: Stop or fault
  stopped --> awaiting_operator: operator continues
  stopped --> failed: operator gives up
  cancelled --> [*]
  skipped --> [*]
  rejected --> [*]
  failed --> [*]
  completed --> [*]
```

## 4. Jetson functions

| Function | New or existing | Notes |
| --- | --- | --- |
| **Web bridge** (`pinchy_web_bridge`) | New | A plain Python process. Outbound HTTPS only, with no ROS motion interfaces. Handles heartbeat, catalog upload, polling, acks, events and the token file. |
| **Validator** | New | The same JSON Schema as the server (`jsonschema` 4.10 is on the Jetson), plus the extra checks. |
| **Inbox spool** | New | `~/pinchy_inbox/JOB_ID/drawing_job.json`, written once and read-only after. Converted parts go next to it. |
| **Placement resolver** | New | Reads an operator setup file: which object is mounted, its seating yaw, and the platform pose (CAD design pose for now, flagged unverified). Later, the AprilTag tracker's pose. |
| **Surface mapper** | New | Patch `u, v` → `base_link` point and outward normal, using the real Dec 2 geometry ([table](../interfaces/drawing_job/README.md#v1-patches-reference-geometry-for-the-jetsons-mapper)). Pen direction is the inward normal. In air mode, an offset of a few mm along the normal. |
| **Stroke ordering and pen-up moves** | New | Nearest-neighbour order to cut travel. Lift along the normal between strokes. |
| **Splitter into parts** | New | Each part is a valid local job: at most 64 steps (raised from 16), 512 waypoints, and an estimated 90 s (the planner's limit is 120 s). |
| **Scene objects** | New | Adds the platform and the mounted object, from the fixture meshes, to the planning scene at the resolved pose. |
| **Job window inbox** | New, in the existing job window | Lists inbox jobs with a text summary. **Run** loads part 1 into the existing plan, preview and Execute flow; **Skip** drops the job and reports `skipped`. |
| **Job window, MotionServer, MoveIt, force monitor, grabber, tracker, hardware adapter** | Existing | Unchanged. All motion still goes through `PlanJob` → RViz preview → operator Execute. |

## 5. Robot hardware

- **Arm:** six STS3215 servos on the URT-2 bus, driven by `ros2_control`.
- **Hand:** the V4 hand, with the FS90 servo clamping the pen (PWM from the
  Jetson), and the force sensor on the pen button read through the ADS1115.
- **Camera:** the RealSense D455, for AprilTag platform tracking.
- **Work area:** the platform and its four objects, and the pen rack.
- **Physical stop:** the e-stop is meant to cut motor power, but it is **not
  wired yet**. Wire and test it before any job that came from the web runs on
  hardware.

## 6. Development plan (web server)

Each milestone ends with tests passing and a short demo.

| # | Today? | Milestone | Deliverables | Done when |
| --- | --- | --- | --- | --- |
| **M0** | ⚠️ Hosting to decide | Decisions | Where it's hosted, domain and TLS. (Decided: no user accounts; the operator is the only gate.) | Written down in this file. |
| **M1** | ✅ | Restructure | App factory, config, database layer, pytest set-up; the current canvas and SVG output still work. | Existing tests pass under the new layout. |
| **M2** | ✅ | Format library | `app/jobs.py` builds and validates `drawing_job` v1 with the shared schema and the extra checks. | Golden tests: `interfaces/drawing_job/examples/` pass, and a set of broken jobs fail with clear reasons. |
| **M3** | ✅ | Catalog and selection screen | Stores the catalog, seeded from the example during development; object and face cards; air-drawing labels; robot online badge. | Disabled patches can't be chosen; an old catalog version is refused. |
| **M4** | ✅ | Canvas page | Canvas with the patch aspect, mm grid, undo and clear, budget meter; posts raw strokes as JSON. | Works with mouse, pen and touch; a drawing over budget can't be submitted. |
| **M5** | ✅ | Processing, submit and status | Server-side drawing processor and job creation; private status link with the event timeline and Cancel. | Unit tests for px → mm, simplify, spacing, splitting and stats; a submitted job validates against the schema; the wrong cancel key is refused. |
| **M6** | ✅ | Request limits | Per-IP rate limit, queue cap, request-size limits. | Tests show the 11th submit in an hour and submits to a full queue are refused, with a clear message. |
| **M7** | ✅ | Robot API and fake robot | The five endpoints; robot token, leases, idempotent events, cancel; `tools/fake_robot.py` replays a full event sequence. | Tests cover lost acks (re-delivery), duplicate events, invalid state changes, a missing or wrong token, and expired leases. |
| **M8** | ⚠️ After hosting is chosen (a lab laptop works today) | Deployment | Chosen host; HTTPS; gunicorn (or the platform's runtime); backups; logs; `/healthz`. | The fake robot completes a job against the deployed server from another network. |
| **M9** | ✅ In mock, once J1–J5 are done | End to end with the Jetson | The Jetson bridge in a mock session takes a real job through to *completed*, drawing in the air in RViz. | One drawing goes from the website to an RViz preview and a mock execution, with status shown on the website. |

### Jetson work needed for M9 (in `robot_software`)

| # | Today? | Work | Done when |
| --- | --- | --- | --- |
| **J1** | ✅ | `pinchy_web_bridge`: heartbeat, catalog, polling, ack, events, inbox | It runs against the deployed server and the fake job flow. |
| **J2** | ✅ Design pose, unverified | Placement setup file and surface mapper for `plane_45_deg.slope` | Mapped points lie on the mesh surface (checked against `Object_45Deg_Plane.stl`). |
| **J3** | ✅ Mock | Converter: ordering, pen-up moves, air mode, splitting, `job_files.normalize` | The example job becomes valid parts that plan in the mock session. |
| **J4** | ✅ Mock | Inbox in the job window (run or skip), and status events | The operator runs part 1 from the inbox; the website shows *planning* and *executing*. |
| **J5** | ✅ Mock | Platform and object in the planning scene | Collision checks include the mounted object at its resolved pose. |
| **J6** | ⚠️ Flat cube faces yes; curved patches need reach checks | The other patches (cube, cylinder, quarter pipe) | Each one maps and plans in the mock session. |

### Hosting (M0): decided 6 Dec

**Vercel, for the demo week.** The team site is on Vercel, and the site is
needed for about a week. Vercel's functions keep no files, so the job store
uses Postgres (Neon, free plan) when `DATABASE_URL` is set, and SQLite
otherwise. The protocol already uses short polling, so nothing else changes.
Steps and the free-plan budget are in [README.md](README.md#host-on-vercel).
A small VM (`deploy/`) remains the option for longer use.

### Blockers outside the web server

- **Pen contact is off on hardware.** Until it's qualified, the pipeline can only
  draw in the air.
- **The e-stop isn't wired.** With no accounts, anyone with the link can queue
  a drawing. The operator's run/skip choice and Execute are the gate, and the
  e-stop is the backstop. Wire it before any web-originated job runs on the
  real arm.
- **Object placement isn't verified.** The platform's design pose and the new
  tag layout are both unconfirmed.
- **Planning is slow.** Recorded sessions took minutes to plan. The status page
  should say so, and each part is planned separately.
- **The robot-side caps** (16 steps and 120 s per job) mean most drawings
  become several parts.
