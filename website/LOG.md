# Web server log

## Web server (M1–M7), 2026-12-06

Milestones M1–M7 of [PLAN.md](PLAN.md) are built in `website/`. M8
(deployment) is not done: hosting is undecided. Example VM files are in
`deploy/` but nothing was deployed.

### What was built

- **M1 Restructure.** `app/` package with `create_app(config)`; settings from
  `PINCHY_*` environment variables (`app/config.py`); SQLite through the
  standard `sqlite3` module (WAL mode, `BEGIN IMMEDIATE` for writes, so
  several gunicorn workers are safe); `flask init-db`; pytest set-up
  (`pytest.ini`, `tests/conftest.py` with a movable clock). The old SVG echo
  endpoint `/api/drawing` and its three tests still pass. The old
  `app.py`, `static/app.js` and `templates/index.html` are replaced.
- **M2 Format library** (`app/jobs.py`). Builds `drawing_job` v1, validates
  it with the shared JSON Schema plus all seven README checks, computes
  `content_sha256` over the canonical JSON, and validates catalogs. Both
  schemas are vendored byte-identical in `app/schemas/` (a test compares them
  with `interfaces/drawing_job/`). Golden tests: both examples validate, the
  example's hash and stats are reproduced, and 17 broken jobs fail with clear
  messages (missing/unknown fields, wrong version, robot coordinates, out of
  bounds, 4 decimals, repeated or too-close points, too long, wrong stats,
  wrong hash, target mismatch, 81-point stroke, no strokes, bad timestamp,
  over 256 KiB), plus catalog mismatch cases.
- **M3 Catalog and selection screen.** The robot's catalog is stored on
  `PUT /api/robot/v1/catalog`. `/` shows object cards, `/objects/<object>`
  face cards with size, surface type, a preview picture and an *Air drawing*
  label when `contact_qualified` is false. Only `enabled` patches are offered;
  `/draw/<disabled patch>` is 404 and submitting to one is 409. Robot badge:
  online, offline after 30 s without a heartbeat, or not connected yet.
  `PINCHY_DEV_SEED_CATALOG=1` loads the example catalog when the database has
  none (off by default).
- **M4 Canvas page** (`/draw/<patch_id>`, `static/draw.js`). Canvas sized to
  the patch's aspect (long side 600 px), 5 mm / 10 mm grid with centre axes
  and a border, undo (button and Ctrl/Cmd+Z), clear, pointer events for
  mouse, pen and touch (one pointer at a time, coalesced events, `touch-action:
  none`), live budget meters for lines, points and drawn length that run the
  same pipeline as the server, submit disabled when empty or over budget,
  live SVG preview and **Download SVG** (real size in mm). Posts
  `{"catalog_version","patch_id","title","canvas_px","strokes"}`.
- **M5 Processing, submit, status.** `app/drawing.py` (pure): aspect check,
  px → mm, clamp, jitter drop, RDP 0.3 mm, round to 0.01 mm inside the patch,
  0.2 mm spacing, taps → dots, split > 80 points with a shared point, stats,
  limits. Submitting builds and validates the job and returns
  `/jobs/<id>?key=<secret>`; only the SHA-256 of the secret is stored. The
  status page shows the state, queue position, part *k* of *n*, progress and
  the event timeline, polls every 3 s until the job is finished, and has a
  Cancel button while the job can be cancelled. Wrong key → 403.
- **M6 Request limits.** 10 submissions per IP per hour (sliding window; the
  11th gets 429 with `Retry-After`), queue cap of 20 waiting jobs (503
  `queue_full`), 1 MB bodies (413), strict input checks. IP addresses are only
  in `submit_log` rows, deleted after an hour. `PINCHY_TRUST_PROXY_HOPS` for
  running behind Caddy.
- **M7 Robot API and fake robot.** The five endpoints under `/api/robot/v1`,
  bearer token checked against a stored SHA-256, 60 s leases with re-delivery,
  idempotent event batches, state-diagram checks, cancel relay in heartbeat
  replies, `/healthz`. Token: `flask --app app robot create-token`,
  `python -m app.tools.robot_token`, or `PINCHY_ROBOT_TOKEN_SHA256`.
  `tools/fake_robot.py` (standard library only) does the whole robot side and
  was run against a real local server over HTTP on 127.0.0.1: a job submitted
  with curl went `queued → delivered → received → converted →
  awaiting_operator → planning → executing → awaiting_operator → planning →
  executing → completed`.
- **Ops extras.** Security headers (CSP allowing only same-origin scripts and
  styles, `nosniff`, `no-referrer`, no framing), `no-store` on status pages,
  example `deploy/` files (gunicorn command in a systemd unit, Caddyfile,
  backup script).

### Test results

```text
$ python -m pytest -q
........................................................................ [ 40%]
........................................................................ [ 80%]
....................................                                     [100%]
180 passed in 17.72s
```

Per file: `test_jobs.py` 47, `test_robot_api.py` 45, `test_drawing.py` 42,
`test_submit.py` 17, `test_catalog.py` 12, `test_app.py` 11,
`test_end_to_end.py` 6 (the fake robot's own code driven against the Flask
test client: completed, cancelled while waiting for the operator, rejected,
skipped, plan failed, wrong catalog). Covered: lost ack → re-delivery after
the lease expires, duplicate and mixed duplicate/new event batches, invalid
transitions (nothing stored), out-of-order events, missing/wrong/unconfigured
token, expired and unknown leases, repeated acks, cancel relay and its end,
late cancel, the 11th submit, full queue, 1 MB limit, wrong cancel key.

The browser code was not run in a real browser (headless Firefox is a snap and
can't use the scratch folder). Instead `draw.js` and `job.js` were run in
QuickJS with stub DOM objects: simulated pointer strokes, undo, over-budget
refusal and submit all behaved, and the budget meter matched the server's
stroke count, point count and drawn length exactly on five random drawings.
That harness is not part of the repo.

### Protocol details settled here (the Jetson bridge should match)

These fill gaps in PLAN.md section 3, including the bridge details sent on
6 Dec. Unless marked as a deviation, they follow that note.

1. **`GET jobs/next`** → `200 {"lease_id", "lease_expires_at", "job"}` or
   `204`. Lease ids look like `ls_…`. Times are RFC 3339 UTC with
   milliseconds (`2026-12-06T21:01:00.000Z`). The job is sent exactly as
   stored (canonical JSON), so its hash checks after parsing.
   **A job is only offered after a heartbeat**: the server uses the most
   recent heartbeat's `accepts.drawing_job` and `catalog_version` (however
   old). No heartbeat yet → `204`.
2. **Ack.** `reason` may be `""`, omitted or `null`. Repeating an ack on the
   same lease with the same result → `204`; with the other result → `409`.
   After a lost ack the job is re-leased with a new `lease_id` and an ack on
   that lease is accepted as normal. Unknown lease, or a lease of another job
   → `409 lease_unknown`; expired → `409 lease_expired` (the job goes back to
   `queued` at once). Unknown job → `404`. 409 bodies are
   `{"error", "message"}`.
3. **Events.** Batches are **all or nothing**: events whose `seq` is already
   stored are skipped, the rest are applied in `seq` order, and if any new
   event isn't allowed the server answers `409` and stores nothing from the
   batch, so resending it later is safe. A new event with a `seq` lower than
   the highest stored one → `409 out_of_order`. 409 bodies:
   `{"error": "transition_not_allowed" | "out_of_order", "message",
   "job_state": <stored state>, "seq": <offending seq>}`. Malformed events →
   `422` with `errors`. Optional keys (`detail`, `part`, `parts`,
   `progress`) may be omitted or `null`; `part` must not exceed `parts`.
   `at` accepts RFC 3339 with or without fractions, `Z` or an offset.
   `progress` is shown as given: parts done / parts, 0..1.
4. **Repeating the current state** (e.g. `executing` with new `progress`) is
   accepted while the job isn't finished. (Deviation: not drawn in the
   diagram.)
5. **Robot `cancelled` events.** Accepted (a) on a job the cancel link
   already cancelled: the robot's confirmation, recorded, state unchanged,
   repeatable; and (b) from `awaiting_operator` (the diagram's edge), e.g.
   if the robot drops a job itself.
6. **Cancel relay.** `cancel_job_ids` lists jobs that are `cancelled`, were
   delivered at least once, and that the robot hasn't yet answered. It stops
   when the robot sends `cancelled` (or `skipped`/`rejected`) for the job, or
   an event showing work started, and in any case 24 h after the cancel
   (`PINCHY_CANCEL_RELAY_HOURS`) so a cancel for a job the robot never had
   doesn't stay forever. Jobs cancelled before any delivery are never listed.
   The bridge should answer a cancel for a job it doesn't have with a
   `cancelled` event too (it will be accepted), or ignore it.
7. **Late cancel (deviation from the diagram).** If the robot reports
   `planning`, `executing`, `plan_failed`, `stopped`, `completed` or `failed`
   for a job whose cancel is still being relayed, the cancel lost the race:
   the job leaves `cancelled` and follows the robot, and the timeline says so.
   Without this the robot's events would be refused forever.
8. **Cancel link** works from `queued`, and from `awaiting_operator` only if
   no part has been planned yet ("before planning"; "until the job starts
   running"). Between parts it is refused. From `delivered`, `received` and
   `converted` it is refused with "try again in a few seconds" (the diagram
   has no edge there).
9. **Heartbeat** must have all PLAN.md fields; `catalog_version` and
   `active_job_id` may be `null`; unknown fields are ignored. Reply
   `{"server_time", "cancel_job_ids"}`.
10. **Catalog.** Besides the schema: `patch_id`s must be unique and equal to
    `object.face`. Re-uploading the same `catalog_version` with different
    contents → `422` (the version must change when a patch changes); the same
    contents again → `204`. A **new** `catalog_version` cancels queued jobs
    made for the old one (they could never be delivered), with a "please draw
    again" note (deviation: server-side cancel not in the diagram).
11. **Bodies that aren't JSON** → `400` on every endpoint. Missing, malformed
    or wrong token → `401` with `WWW-Authenticate: Bearer`.
12. **Stats** lengths are rounded to 0.1 mm, as in the example job. The
    validator allows 0.1 mm difference (plus 1e-9 float slack); bounds and
    the 0.2 mm spacing also get 1e-9 slack. The 3-decimal rule is checked on
    every number in the job (`round(x, 3) == x`). The 256 KiB limit is
    measured on the canonical JSON including `content_sha256`.
13. **`target.patch_id` must equal `object.face`** (my reading of "object and
    face repeat the patch and must agree with it"), checked with or without a
    catalog.

### Other deviations from PLAN.md and the brief, and why

- **Processing order.** PLAN lists spacing before rounding. Rounding to
  0.01 mm comes first here, then the 0.2 mm spacing (with a 1e-6 mm margin),
  so rounding can't bring two points under 0.2 mm. Rounding never leaves the
  patch: a value that would round past the edge steps back 0.01 mm (an
  84.85 mm patch's edge, 42.425, becomes 42.42).
- **Jitter step.** Points within 0.05 mm of the previous one are dropped
  before RDP. It keeps RDP's input small and changes nothing visible (the
  tolerance is 0.3 mm).
- **Aspect check** is relative: `|(w/h) / (width/height) − 1| ≤ 1 %`.
- **Raw input limits** not in PLAN: at most 200 raw strokes, 5,000 points per
  raw stroke and 20,000 raw points; `canvas_px` whole numbers 1–4096; unknown
  fields refused; NaN/infinity and booleans refused. The canvas starts a new
  stroke if one line reaches 5,000 points. The title is cleaned of control
  characters; empty becomes "Untitled drawing"; over 80 characters is refused.
- **The rate limit counts accepted jobs**, not refused requests. Queue full is
  `503` (with `Retry-After: 300`), rate limited is `429`.
- **Status API** takes the key in an `X-Job-Key` header (the page uses it) as
  well as `?key=`, so polling doesn't put the key in more URLs. Unknown job →
  404, wrong key → 403.
- **Selection screen.** Objects with no enabled face aren't cards; they are
  named in one "Not available yet" line, as are disabled faces of an
  available object.
- **Module layout.** PLAN's suggested layout plus `app/job_store.py` (queue
  SQL), `app/public.py` (canvas, submit, status, cancel routes),
  `app/previews.py`, `app/clock.py`, `app/config.py` and
  `app/tools/robot_token.py`. Templates and static files stay at the top of
  `website/`.
- **Logs** are plain `key=value` lines through Flask's logger, not JSON.
  No IP addresses are logged by the app.

### Open issues

- Not tried on real devices. Check mouse, pen and touch on a phone and a
  tablet (drawing near the edges, scrolling not triggered, undo, submit).
- Old jobs and events are kept forever; there is no retention policy yet.
- Worst case processing is about 2 s on this Jetson for the largest raw
  request (20,000 points of spiral). Fine behind the rate limit, but worth
  watching on a small VM.
- M8: hosting, HTTPS, backups and the "fake robot from another network" check
  are still to do once a host is chosen (`deploy/` has a starting point).
- The cancel race (operator presses Plan just as the visitor cancels) ends with
  the drawing going ahead; the status page explains it. If the team prefers
  the opposite, the bridge would have to refuse to plan jobs it has seen
  cancelled, and the server would refuse those events.
- `PINCHY_TRUST_PROXY_HOPS` must match the real proxy chain on the host, or
  the per-IP limit can be bypassed or applied to the proxy.

## Jetson side (J1–J5) and M9, 2026-12-06

The robot side is logged in
[`robot_software/docs/drawing_pipeline.md`](../robot_software/docs/drawing_pipeline.md).
In short: the bridge (`pinchy_web_bridge`) was run against this server on
127.0.0.1. It uploaded its catalog, took a drawing submitted through
`POST /api/jobs`, and acked it after its own validation. A part was planned and
executed in the mock session, and the status page showed every state up to
**completed** (`robot_software/tools/drawing_mock_e2e.py`). The bridge follows
the protocol details above, including all-or-nothing event batches: on a 409 it
resends the events before the refused `seq` and skips only that one.

## Simplified, 2026-12-06 evening

- **No SVG.** The robot only takes the JSON job, so the canvas page's SVG
  preview and **Download SVG** button, and the old `POST /api/drawing` SVG
  echo endpoint (and its three tests), are gone. Drawings still appear as
  small inline pictures drawn from the JSON on the face and status pages.
- **Job format.** `tool`, `frame`, `units` (each allowed one value) and
  `processing` (written, never read) are removed from `drawing_job` v1.
- **Strict JSON.** Request bodies with `NaN` or `Infinity` are a 400.
- **Code clean-up** (from a review; 85 fewer lines in `app/`). JSON errors and
  SHA-256 have one helper each (`public.json_error`, `public.sha256_hex`).
  The robot API's body parsing aborts instead of returning a pair. Dead
  constants and one-caller wrappers are gone. `draw.js` draws a live segment
  with `drawStroke`, and unused CSS and template arguments are removed.
  Fixed: a malformed `events` body (`{"events": 5}`) was a 500; it is now a
  422. 185 tests pass. `draw.js` was run under `gjs` with a fake DOM: draw,
  tap, send, and a non-JSON 502 reply. The simplified site and bridge were
  run together: submit → delivered → received → converted → awaiting_operator.

## Vercel hosting, 2026-12-06 night

Hosting is decided: Vercel, for the demo week (PLAN.md M0). Not deployed yet.

- **Postgres when `DATABASE_URL` is set** (Neon on Vercel), SQLite otherwise,
  so local use and the tests are unchanged. The SQL is written once:
  `app/db.py` gives psycopg sqlite3's `?` placeholders and rows by column name,
  timestamps are `DOUBLE PRECISION` (Postgres `REAL` is 4 bytes), and the
  three positional reads now name their columns. Writes take a Postgres
  advisory lock, the equivalent of SQLite's `BEGIN IMMEDIATE`: 24 submits at
  once all got their own queue place; without the lock 22 crashed on the
  unique `queue_rank`.
- Event `seq`, `part` and `parts` are capped at 2³¹−1: a larger number was a
  500 on either database, now a 422.
- On Vercel (`VERCEL=1`) one proxy is trusted by default, so the per-IP limit
  sees visitors, not Vercel's edge.
- `vercel.json`: the Next.js studio and the Flask site as two services of one
  project, with traefik's path split. Steps and the free-plan budget are in
  README.md, *Host on Vercel*.
- Checked: 188 tests pass on SQLite and on Postgres 16 (`PINCHY_TEST_DATABASE_URL`);
  the real Jetson bridge (`--once`, scratch inbox) against the site on
  Postgres: catalog, heartbeat, submit → delivered → received → converted →
  awaiting_operator. Not checked: a Vercel build; the first preview deploy is
  the test of `vercel.json`.
