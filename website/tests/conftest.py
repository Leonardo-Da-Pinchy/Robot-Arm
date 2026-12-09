import os
import uuid

import psycopg
from psycopg import sql
from psycopg.conninfo import make_conninfo

import copy
import json
from datetime import datetime, timezone
from pathlib import Path

import pytest

from app import create_app
from app.clock import iso
from app.robot_api import create_token

WEBSITE_DIR = Path(__file__).resolve().parents[1]
INTERFACE_DIR = WEBSITE_DIR.parent / "interfaces" / "drawing_job"
EXAMPLES_DIR = INTERFACE_DIR / "examples"

START = datetime(2026, 12, 6, 21, 0, 0, tzinfo=timezone.utc).timestamp()


class FakeClock:
    """A clock the tests move by hand."""

    def __init__(self, start=START):
        self.now = start

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


def load_example(name):
    return json.loads((EXAMPLES_DIR / name).read_text(encoding="utf-8"))


@pytest.fixture
def example_catalog():
    return load_example("surface_catalog.example.json")


@pytest.fixture
def example_job():
    return load_example("drawing_job.example.json")


@pytest.fixture
def clock():
    return FakeClock()


@pytest.fixture
def database_url(monkeypatch):
    url = os.environ["PINCHY_TEST_DATABASE_URL"]
    schema = "test_" + uuid.uuid4().hex
    with psycopg.connect(url, autocommit=True) as conn:
        conn.execute(sql.SQL("CREATE SCHEMA {}").format(sql.Identifier(schema)))
        scoped = make_conninfo(url, options="-c search_path=" + schema)
        monkeypatch.setenv("DATABASE_URL", scoped)
        try:
            yield scoped
        finally:
            conn.execute(sql.SQL("DROP SCHEMA {} CASCADE").format(sql.Identifier(schema)))


@pytest.fixture
def make_app(database_url, clock):
    def factory(**overrides):
        config = {
            "TESTING": True,
            "DATABASE_URL": database_url,
            "DEV_ASSUME_ONLINE": False,
            "CLOCK": clock,
            "DEV_SEED_CATALOG": False,
            "ROBOT_TOKEN_SHA256": "",
            "TRUST_PROXY_HOPS": 0,
            "MAX_CONTENT_LENGTH": 1024 * 1024,
            "SUBMIT_LIMIT_PER_HOUR": 10,
            "QUEUE_CAP": 20,
            "LEASE_SECONDS": 60.0,
            "ROBOT_OFFLINE_AFTER_S": 30.0,
            "CANCEL_RELAY_HOURS": 24.0,
        }
        config.update(overrides)
        return create_app(config)

    return factory


@pytest.fixture
def app(make_app):
    return make_app()


@pytest.fixture
def client(app):
    return app.test_client()


@pytest.fixture
def robot_token(app):
    with app.app_context():
        from app.db import get_db

        return create_token(get_db(), START)


class Robot:
    """Calls the robot API the way the Jetson bridge does."""

    def __init__(self, client, token, clock):
        self.client = client
        self.token = token
        self.clock = clock
        self.seq = {}

    def headers(self, token=None):
        return {"Authorization": f"Bearer {token or self.token}"}

    def put_catalog(self, catalog):
        return self.client.put("/api/robot/v1/catalog", json=catalog, headers=self.headers())

    def heartbeat(self, **overrides):
        body = {
            "robot_id": "pinchy-1",
            "sent_at": iso(self.clock(), millis=True),
            "bridge_version": "test",
            "accepts": {"drawing_job": [1]},
            "catalog_version": "2026-12-06.1",
            "session": "mock",
            "contact_enabled": False,
            "active_job_id": None,
            "inbox_count": 0,
        }
        body.update(overrides)
        return self.client.post("/api/robot/v1/heartbeat", json=body, headers=self.headers())

    def next(self):
        return self.client.get("/api/robot/v1/jobs/next", headers=self.headers())

    def ack(self, job_id, lease_id, result="received", reason=""):
        return self.client.post(f"/api/robot/v1/jobs/{job_id}/ack",
                                json={"lease_id": lease_id, "result": result, "reason": reason},
                                headers=self.headers())

    def event(self, job_id, state, seq=None, **fields):
        """Send one event with the next seq for this job (or the given one)."""
        if seq is None:
            seq = self.seq.get(job_id, 0) + 1
        self.seq[job_id] = max(seq, self.seq.get(job_id, 0))
        event = {"seq": seq, "at": iso(self.clock(), millis=True), "state": state, "detail": ""}
        event.update(fields)
        return self.events(job_id, [event])

    def events(self, job_id, events):
        return self.client.post(f"/api/robot/v1/jobs/{job_id}/events", json={"events": events},
                                headers=self.headers())


@pytest.fixture
def robot(client, robot_token, clock):
    return Robot(client, robot_token, clock)


@pytest.fixture
def ready(robot, example_catalog):
    """Catalog uploaded and a fresh heartbeat: the robot can take jobs."""
    assert robot.put_catalog(example_catalog).status_code == 204
    assert robot.heartbeat().status_code == 200
    return robot


SMILEY = [
    [[150, 150], [150, 200]],
    [[350, 150], [350, 200]],
    [[120, 380], [200, 440], [300, 460], [400, 440], [480, 380]],
    [[300, 300]],
]


def drawing_payload(**overrides):
    payload = {
        "catalog_version": "2026-12-06.1",
        "patch_id": "plane_45_deg.slope",
        "title": "Smiley",
        "canvas_px": [660, 800],  # the example plane patch is 66 x 80 mm
        "strokes": copy.deepcopy(SMILEY),
    }
    payload.update(overrides)
    return payload


def submit(client, ip="198.51.100.7", **overrides):
    return client.post("/api/jobs", json=drawing_payload(**overrides), environ_base={"REMOTE_ADDR": ip})


@pytest.fixture
def submitted(client, ready):
    """A queued job: (job_id, key)."""
    response = submit(client)
    assert response.status_code == 201, response.get_json()
    data = response.get_json()
    key = data["status_url"].split("key=", 1)[1]
    return data["job_id"], key
