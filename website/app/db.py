"""SQLite storage: connection per request, schema, and write transactions.

Tables (PLAN.md section 2, "Job store"):

- ``jobs``: the immutable drawing_job JSON, its state, timestamps and a hash of
  the cancel secret. Nothing about who drew it.
- ``job_events``: the status timeline. Robot events carry the robot's ``seq``.
- ``robot``: a single row with the robot token's SHA-256, the last heartbeat
  and the last uploaded surface catalog.
- ``leases``: one row per delivery of a job to the robot.
- ``submit_log``: per-IP submit times for the rate limit, purged after an hour.

There is no user table.
"""

import sqlite3
from contextlib import contextmanager
from pathlib import Path

import click
from flask import current_app, g

SCHEMA_VERSION = 2

SCHEMA = """
CREATE TABLE IF NOT EXISTS jobs (
  job_id          TEXT PRIMARY KEY,
  job_json        TEXT NOT NULL,
  format_version  INTEGER NOT NULL,
  catalog_version TEXT NOT NULL,
  patch_id        TEXT NOT NULL,
  title           TEXT NOT NULL,
  state           TEXT NOT NULL,
  cancel_key_hash TEXT NOT NULL,
  created_at      REAL NOT NULL,
  updated_at      REAL NOT NULL,
  started_at      REAL,
  cancelled_at    REAL,
  -- 1 while the cancel is listed in heartbeat replies (cancel_job_ids)
  cancel_relay    INTEGER NOT NULL DEFAULT 0,
  delivery_count  INTEGER NOT NULL DEFAULT 0,
  last_seq        INTEGER NOT NULL DEFAULT 0,
  part            INTEGER,
  parts           INTEGER,
  progress        REAL
);
CREATE INDEX IF NOT EXISTS jobs_state_created ON jobs (state, created_at);

CREATE TABLE IF NOT EXISTS job_events (
  id          INTEGER PRIMARY KEY AUTOINCREMENT,
  job_id      TEXT NOT NULL REFERENCES jobs (job_id),
  source      TEXT NOT NULL CHECK (source IN ('server', 'robot')),
  seq         INTEGER,
  at          TEXT NOT NULL,
  received_at REAL NOT NULL,
  state       TEXT NOT NULL,
  detail      TEXT,
  part        INTEGER,
  parts       INTEGER,
  progress    REAL,
  UNIQUE (job_id, seq)
);
CREATE INDEX IF NOT EXISTS job_events_job ON job_events (job_id, id);

CREATE TABLE IF NOT EXISTS robot (
  id                 INTEGER PRIMARY KEY CHECK (id = 1),
  token_sha256       TEXT,
  token_created_at   REAL,
  last_heartbeat_at  REAL,
  heartbeat_json     TEXT,
  catalog_json       TEXT,
  catalog_version    TEXT,
  catalog_updated_at REAL
);
INSERT OR IGNORE INTO robot (id) VALUES (1);

CREATE TABLE IF NOT EXISTS leases (
  lease_id   TEXT PRIMARY KEY,
  job_id     TEXT NOT NULL REFERENCES jobs (job_id),
  issued_at  REAL NOT NULL,
  expires_at REAL NOT NULL,
  status     TEXT NOT NULL CHECK (status IN ('active', 'acked', 'expired', 'closed')),
  result     TEXT,
  acked_at   REAL
);
CREATE INDEX IF NOT EXISTS leases_job ON leases (job_id, status);

CREATE TABLE IF NOT EXISTS submit_log (
  ip TEXT NOT NULL,
  at REAL NOT NULL
);
CREATE INDEX IF NOT EXISTS submit_log_ip_at ON submit_log (ip, at);
"""


def connect(path):
    """Open a connection in autocommit mode; writes use ``transaction()``."""
    if path != ":memory:":
        Path(path).parent.mkdir(parents=True, exist_ok=True)
    conn = sqlite3.connect(path, timeout=10, isolation_level=None)
    conn.row_factory = sqlite3.Row
    conn.execute("PRAGMA foreign_keys = ON")
    conn.execute("PRAGMA busy_timeout = 10000")
    if path != ":memory:":
        conn.execute("PRAGMA journal_mode = WAL")
    return conn


def init_db(conn):
    conn.executescript(SCHEMA)
    with transaction(conn):
        if "queue_rank" not in {r["name"] for r in conn.execute("PRAGMA table_info(jobs)")}:
            conn.execute("ALTER TABLE jobs ADD COLUMN queue_rank INTEGER")
            conn.execute("""WITH ranks AS MATERIALIZED (
                SELECT job_id, ROW_NUMBER() OVER (ORDER BY created_at, job_id) AS rank FROM jobs
            ) UPDATE jobs SET queue_rank = (SELECT rank FROM ranks WHERE ranks.job_id = jobs.job_id)""")
        conn.execute("CREATE UNIQUE INDEX IF NOT EXISTS jobs_queue_rank ON jobs(queue_rank)")
        conn.execute(f"PRAGMA user_version = {SCHEMA_VERSION}")


def get_db():
    """The request's connection, opened on first use."""
    if "db" not in g:
        g.db = connect(current_app.config["DB_PATH"])
    return g.db


def close_db(_error=None):
    conn = g.pop("db", None)
    if conn is not None:
        conn.close()


@contextmanager
def transaction(conn=None):
    """``BEGIN IMMEDIATE`` ... ``COMMIT``: one writer at a time, across workers."""
    conn = conn or get_db()
    conn.execute("BEGIN IMMEDIATE")
    try:
        yield conn
    except BaseException:
        conn.execute("ROLLBACK")
        raise
    conn.execute("COMMIT")


@click.command("init-db")
def init_db_command():
    """Create the database tables if they don't exist."""
    init_db(get_db())
    click.echo(f"Database ready at {current_app.config['DB_PATH']}")


def init_app(app):
    app.teardown_appcontext(close_db)
    app.cli.add_command(init_db_command)
    with app.app_context():
        init_db(get_db())
