# Leonardo Da Pinchy web server

Visitors pick an object and a face, draw on a canvas shaped like that face, and
submit. The server turns the drawing into a
[`drawing_job` v1](../interfaces/drawing_job/README.md) and queues it; the
Jetson fetches it over the robot API, and the operator at the robot decides
whether it runs. There are no user accounts: the only credential is the robot
token. The design is in [PLAN.md](PLAN.md); what was built and how it differs
is in [LOG.md](LOG.md).

## Layout

```text
app/__init__.py      create_app(config): config, database, blueprints, error pages, security headers
app/config.py        settings from PINCHY_* environment variables
app/db.py            schema, per-request connection, write transactions, `flask init-db`;
                     SQLite, or Postgres when DATABASE_URL is set
app/jobs.py          drawing_job v1 builder and validator, content hash, stats, state machine
app/schemas/         copies of interfaces/drawing_job/*.schema.json (a test checks they match)
app/drawing.py       canvas pixels -> mm strokes (pure functions)
app/catalog.py       catalog storage, robot online status, selection screen
app/public.py        canvas page, submit, status page, cancel link, /healthz
app/job_store.py     job queue: leases, acks, robot events, cancel relay
app/limits.py        per-IP submit limit and queue cap
app/robot_api.py     /api/robot/v1 and `flask robot create-token`
app/previews.py      SVG pictures for the pages
app/tools/robot_token.py   `python -m app.tools.robot_token`
templates/, static/  pages; static/draw.js is the canvas, static/job.js the status page
tools/fake_robot.py  stands in for the Jetson bridge (standard library only)
deploy/              example VM files (gunicorn, systemd, Caddy); not used
vercel.json          Vercel: the Next.js studio and the Flask site as one project
tests/               unit, API and end-to-end tests
```

## Run it locally

```sh
cd website
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements-dev.txt

# Load the example surface catalog (development only) and start the server.
export PINCHY_DEV_SEED_CATALOG=1
flask --app app run --host 127.0.0.1 --port 5000
```

Open <http://127.0.0.1:5000>. The database goes to `instance/pinchy.sqlite3`
unless `PINCHY_DB_PATH` says otherwise. Plain HTTP on 127.0.0.1 is fine for
development; use HTTPS (e.g. Caddy, see `deploy/`) anywhere else.

Without the seed flag, the selection screen stays empty until the robot (or
the fake robot) uploads a catalog.

## Robot token

The robot API needs `Authorization: Bearer <token>`. The server stores only
the token's SHA-256. Any of these works:

```sh
flask --app app robot create-token          # prints a new token once; replaces the old one
python -m app.tools.robot_token             # the same, without the flask command
export PINCHY_ROBOT_TOKEN_SHA256=$(printf %s "$TOKEN" | sha256sum | cut -d' ' -f1)   # takes precedence
```

Run the first two from `website/` with the same `PINCHY_DB_PATH` (or
`DATABASE_URL`) as the server. On the Jetson the token lives in `~/.config/pinchy/web_bridge.token`
(`chmod 600`).

## Fake robot

`tools/fake_robot.py` plays the Jetson bridge: it uploads a catalog, sends
heartbeats, polls, checks and acks a job, and replays the events through to
`completed`.

```sh
flask --app app robot create-token > /tmp/pinchy.token     # once
flask --app app run --host 127.0.0.1 --port 5000 &          # the server
# draw something at http://127.0.0.1:5000, then:
python tools/fake_robot.py --url http://127.0.0.1:5000 --token-file /tmp/pinchy.token
```

Options: `--parts N`, `--outcome complete|skip|reject|plan_fail`,
`--step-delay S` (seconds between events, default 1), `--jobs N` (0 = keep
going), `--wait S` (give up when idle), `--catalog FILE` (default: the example
catalog in `interfaces/`). Watch the job's status page while it runs.

## Tests

```sh
cd website
python -m pytest -q
# The same tests on Postgres. The database is EMPTIED before every test.
PINCHY_TEST_DATABASE_URL=postgresql://localhost/pinchy_test python -m pytest -q
```

## Settings

| Variable | Default | Meaning |
| --- | --- | --- |
| `DATABASE_URL` | unset | Postgres URL; when set, used instead of the SQLite file |
| `PINCHY_DB_PATH` | `website/instance/pinchy.sqlite3` | SQLite file |
| `PINCHY_DEV_SEED_CATALOG` | off | Load the example catalog if the database has none. Development only. |
| `PINCHY_DEV_SEED_CATALOG_PATH` | `interfaces/drawing_job/examples/surface_catalog.example.json` | Catalog to seed |
| `PINCHY_ROBOT_TOKEN_SHA256` | unset | Robot token hash; overrides the stored one |
| `PINCHY_MAX_BODY_BYTES` | 1048576 | Largest request body |
| `PINCHY_SUBMIT_LIMIT_PER_HOUR` | 10 | Jobs per IP address per hour |
| `PINCHY_QUEUE_CAP` | 20 | Waiting jobs (queued up to awaiting_operator) before submissions are refused |
| `PINCHY_LEASE_SECONDS` | 60 | Delivery lease |
| `PINCHY_ROBOT_OFFLINE_AFTER_S` | 30 | Robot shown offline after this long without a heartbeat |
| `PINCHY_CANCEL_RELAY_HOURS` | 24 | Longest a cancel is listed in heartbeat replies |
| `PINCHY_TRUST_PROXY_HOPS` | 0 (1 on Vercel) | Proxies in front (1 behind Caddy), for the client IP |
| `PINCHY_LOG_LEVEL` | INFO | Log level |

## Routes

Pages: `/` (objects), `/objects/<object>` (faces), `/draw/<patch_id>`
(canvas), `/jobs/<job_id>?key=<secret>` (status). Public API:

| Request | Notes |
| --- | --- |
| `POST /api/jobs` | `{"catalog_version", "patch_id", "title", "canvas_px": [w, h], "strokes": [[[x, y], ...], ...]}` in canvas pixels → `201 {job_id, status_url, stats}`. Errors: 400 malformed, 409 `catalog_changed` / `patch_unavailable`, 413 too large, 422 with `errors` (bad input, `aspect_mismatch`, `over_budget`), 429 `rate_limited` (with `Retry-After`), 503 `queue_full` / `no_catalog`. |
| `GET /api/jobs/<id>` | Status and timeline. Key in `X-Job-Key` (or `?key=`). 403 wrong key, 404 unknown job. |
| `POST /api/jobs/<id>/cancel` | `{"key": ...}` (or `X-Job-Key`). 200 with the new status, 409 `not_cancellable`. |
| `GET /api/status` | Robot online status, catalog version, queue length. |
| `GET /healthz` | `200 {"status": "ok"}` when the database answers. |

Robot API, `/api/robot/v1` (PLAN.md section 3; details and resolved
ambiguities in LOG.md): `PUT catalog`, `POST heartbeat`, `GET jobs/next`,
`POST jobs/<id>/ack`, `POST jobs/<id>/events`.

## Privacy

Nothing about who drew a job is stored: no names, no accounts. IP addresses
are kept only in `submit_log` for the rate limit and deleted after an hour.
Keep web server access logs off in deployment (see `deploy/README.md`).

## Host on Vercel

`vercel.json` makes this folder one Vercel project with two services, split
like traefik does in `compose.yaml`: the Next.js studio gets `/studio`,
`/studio-drawing.js`, `/_next/`, `/models/` and `/icons/`; the Flask site gets
everything else. Vercel keeps no files, so the site uses Postgres there.

1. In Vercel, **Add New → Project**, import this repository and set the root
   directory to `website`.
2. **Storage → Neon** (Marketplace, free plan) and connect it to the project.
   It sets `DATABASE_URL`; the tables are created on the first request.
3. Environment variables:
   - `PINCHY_ROBOT_TOKEN_SHA256`: on the Jetson,
     `tr -d '[:space:]' < ~/.config/pinchy/web_bridge.token | sha256sum | cut -d' ' -f1`
   - `PINCHY_SUBMIT_LIMIT_PER_HOUR`, for example `60` at a demo: visitors on
     the same Wi-Fi share one address, so the default 10 per hour is for the
     whole room. The queue cap (20 waiting) still applies.
4. Deploy to **production** and give the bridge that URL:
   `ros2 run pinchy_web_bridge web_bridge --server https://<project>.vercel.app`.
   Preview deployments sit behind Vercel's login, which the bridge can't pass.

Free-plan budget: the bridge makes about 26,000 requests a day (heartbeat every
10 s, poll every 5 s), about 180,000 a week against Vercel Hobby's 1 million a
month. While it runs, the Neon database never sleeps: about 42 of its 100
compute-hours a week. For more than about two weeks, stop the bridge when
nobody is at the robot. Hobby is for non-commercial use.

## Local WebGL drawing studio

With Docker Engine in Ubuntu WSL and the shared Traefik router running, run
these commands from this directory:

```sh
docker compose run --rm frontend npm ci
docker compose run --rm frontend npm run build
docker compose up -d --build
```

Open http://web.leonardo-da-pinchy.localhost/ for the surface catalog and job
workflow, or /studio for the standalone Next.js drawing canvas and CAD preview.
The studio sends SVG to a plain-text preview endpoint. To queue a drawing for
the robot, start from the catalog. For a separate worktree set a unique
COMPOSE_PROJECT_NAME and open web.<project-name>.localhost.
