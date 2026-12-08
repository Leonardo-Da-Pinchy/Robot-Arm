"""Storage: connection per request, schema, and write transactions.

SQLite by default (a file, ``PINCHY_DB_PATH``). Postgres when ``DATABASE_URL``
is set: Vercel's functions keep no files, so the hosted site uses Postgres
(Neon, which sets ``DATABASE_URL``). The SQL is written once for both.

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

# REAL is 4 bytes in Postgres, too coarse for epoch seconds; SQLite reads
# DOUBLE PRECISION as REAL. {id} is the one column the two spell differently.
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
  created_at      DOUBLE PRECISION NOT NULL,
  updated_at      DOUBLE PRECISION NOT NULL,
  started_at      DOUBLE PRECISION,
  cancelled_at    DOUBLE PRECISION,
  -- 1 while the cancel is listed in heartbeat replies (cancel_job_ids)
  cancel_relay    INTEGER NOT NULL DEFAULT 0,
  delivery_count  INTEGER NOT NULL DEFAULT 0,
  last_seq        INTEGER NOT NULL DEFAULT 0,
  part            INTEGER,
  parts           INTEGER,
  progress        DOUBLE PRECISION,
  queue_rank      INTEGER
);
CREATE INDEX IF NOT EXISTS jobs_state_created ON jobs (state, created_at);

CREATE TABLE IF NOT EXISTS job_events (
  id          {id},
  job_id      TEXT NOT NULL REFERENCES jobs (job_id),
  source      TEXT NOT NULL CHECK (source IN ('server', 'robot')),
  seq         INTEGER,
  at          TEXT NOT NULL,
  received_at DOUBLE PRECISION NOT NULL,
  state       TEXT NOT NULL,
  detail      TEXT,
  part        INTEGER,
  parts       INTEGER,
  progress    DOUBLE PRECISION,
  UNIQUE (job_id, seq)
);
CREATE INDEX IF NOT EXISTS job_events_job ON job_events (job_id, id);

CREATE TABLE IF NOT EXISTS robot (
  id                 INTEGER PRIMARY KEY CHECK (id = 1),
  token_sha256       TEXT,
  token_created_at   DOUBLE PRECISION,
  last_heartbeat_at  DOUBLE PRECISION,
  heartbeat_json     TEXT,
  catalog_json       TEXT,
  catalog_version    TEXT,
  catalog_updated_at DOUBLE PRECISION
);
INSERT INTO robot (id) VALUES (1) ON CONFLICT DO NOTHING;

CREATE TABLE IF NOT EXISTS leases (
  lease_id   TEXT PRIMARY KEY,
  job_id     TEXT NOT NULL REFERENCES jobs (job_id),
  issued_at  DOUBLE PRECISION NOT NULL,
  expires_at DOUBLE PRECISION NOT NULL,
  status     TEXT NOT NULL CHECK (status IN ('active', 'acked', 'expired', 'closed')),
  result     TEXT,
  acked_at   DOUBLE PRECISION
);
CREATE INDEX IF NOT EXISTS leases_job ON leases (job_id, status);

CREATE TABLE IF NOT EXISTS submit_log (
  ip TEXT NOT NULL,
  at DOUBLE PRECISION NOT NULL
);
CREATE INDEX IF NOT EXISTS submit_log_ip_at ON submit_log (ip, at);
"""
QUEUE_RANK_INDEX = "CREATE UNIQUE INDEX IF NOT EXISTS jobs_queue_rank ON jobs (queue_rank)"
WRITE_LOCK = 1  # Postgres advisory lock that stands in for SQLite's one-writer rule


class Postgres:
    """A psycopg connection with the part of sqlite3's interface the app uses:
    ``execute`` with ``?`` placeholders (the SQL has no ``?`` or ``%`` otherwise)
    and rows read by column name."""

    def __init__(self, url):
        import psycopg  # only needed for Postgres
        from psycopg.rows import dict_row

        # No server-side prepared statements: Neon's pooled endpoint is PgBouncer.
        self.conn = psycopg.connect(url, autocommit=True, row_factory=dict_row, prepare_threshold=None)

    def execute(self, sql, params=None):
        return self.conn.execute(sql.replace("?", "%s"), params)

    def close(self):
        self.conn.close()


def connect(config):
    """Open a connection in autocommit mode; writes use ``transaction()``."""
    if config.get("DATABASE_URL"):
        return Postgres(config["DATABASE_URL"])
    path = config["DB_PATH"]
    if path != ":memory:":
        Path(path).parent.mkdir(parents=True, exist_ok=True)
    conn = sqlite3.connect(path, timeout=10, isolation_level=None)
    conn.row_factory = sqlite3.Row
    conn.execute("PRAGMA foreign_keys = ON")
    if path != ":memory:":
        conn.execute("PRAGMA journal_mode = WAL")
    return conn


def init_db(conn):
    if isinstance(conn, Postgres):
        with transaction(conn):  # the lock stops two cold starts creating tables at once
            conn.execute(SCHEMA.format(id="INTEGER GENERATED ALWAYS AS IDENTITY PRIMARY KEY"))
            conn.execute(QUEUE_RANK_INDEX)
        return
    conn.executescript(SCHEMA.format(id="INTEGER PRIMARY KEY AUTOINCREMENT"))
    with transaction(conn):
        if "queue_rank" not in {r["name"] for r in conn.execute("PRAGMA table_info(jobs)")}:
            # Files made before the job queue could be reordered.
            conn.execute("ALTER TABLE jobs ADD COLUMN queue_rank INTEGER")
            conn.execute("""WITH ranks AS MATERIALIZED (
                SELECT job_id, ROW_NUMBER() OVER (ORDER BY created_at, job_id) AS rank FROM jobs
            ) UPDATE jobs SET queue_rank = (SELECT rank FROM ranks WHERE ranks.job_id = jobs.job_id)""")
        conn.execute(QUEUE_RANK_INDEX)
        conn.execute(f"PRAGMA user_version = {SCHEMA_VERSION}")


def get_db():
    """The request's connection, opened on first use."""
    if "db" not in g:
        g.db = connect(current_app.config)
    return g.db


def close_db(_error=None):
    conn = g.pop("db", None)
    if conn is not None:
        conn.close()


@contextmanager
def transaction(conn=None):
    """One writer at a time, across workers and instances: SQLite's ``BEGIN
    IMMEDIATE``, or a Postgres transaction that first takes the write lock."""
    conn = conn or get_db()
    if isinstance(conn, Postgres):
        conn.execute("BEGIN")
        conn.execute("SELECT pg_advisory_xact_lock(?)", (WRITE_LOCK,))
    else:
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
    click.echo("Database ready" + ("" if current_app.config.get("DATABASE_URL") else f" at {current_app.config['DB_PATH']}"))


def init_app(app):
    app.teardown_appcontext(close_db)
    app.cli.add_command(init_db_command)
    with app.app_context():
        init_db(get_db())
