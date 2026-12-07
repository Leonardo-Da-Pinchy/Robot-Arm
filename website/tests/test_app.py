"""M1: app factory, config, database, and the old SVG endpoint."""

import sqlite3

from app import create_app
from app.config import load_config


def test_svg_is_returned_as_plain_source(client):
    svg = b'<svg xmlns="http://www.w3.org/2000/svg"><polyline points="0,0 10,20"/></svg>'
    response = client.post("/api/drawing", data=svg, content_type="image/svg+xml")
    assert response.status_code == 200
    assert response.mimetype == "text/plain"
    assert response.data == svg


def test_other_content_types_are_rejected(client):
    response = client.post("/api/drawing", json={"strokes": []})
    assert response.status_code == 415


def test_empty_svg_is_rejected(client):
    response = client.post("/api/drawing", data=b" ", content_type="image/svg+xml")
    assert response.status_code == 400


def test_config_comes_from_environment(monkeypatch, tmp_path):
    monkeypatch.setenv("PINCHY_DB_PATH", str(tmp_path / "env.sqlite3"))
    monkeypatch.setenv("PINCHY_QUEUE_CAP", "7")
    monkeypatch.setenv("PINCHY_DEV_SEED_CATALOG", "yes")
    config = load_config()
    assert config["DB_PATH"] == str(tmp_path / "env.sqlite3")
    assert config["QUEUE_CAP"] == 7
    assert config["DEV_SEED_CATALOG"] is True


def test_seeding_is_off_by_default(monkeypatch):
    monkeypatch.delenv("PINCHY_DEV_SEED_CATALOG", raising=False)
    assert load_config()["DEV_SEED_CATALOG"] is False


def test_database_tables_are_created(app):
    conn = sqlite3.connect(app.config["DB_PATH"])
    tables = {row[0] for row in conn.execute("SELECT name FROM sqlite_master WHERE type = 'table'")}
    assert {"jobs", "job_events", "robot", "leases", "submit_log"} <= tables
    # No table about people.
    assert not any("user" in name for name in tables)


def test_healthz(client):
    response = client.get("/healthz")
    assert response.status_code == 200
    assert response.get_json() == {"status": "ok"}


def test_security_headers(client):
    response = client.get("/")
    assert response.headers["X-Content-Type-Options"] == "nosniff"
    assert response.headers["Referrer-Policy"] == "no-referrer"
    assert "script-src 'self'" in response.headers["Content-Security-Policy"]


def test_api_errors_are_json(client):
    response = client.get("/api/jobs/nope")
    assert response.status_code == 404
    assert response.is_json


def test_pages_have_no_inline_scripts_or_styles(client, robot, example_catalog):
    """The CSP allows only same-origin scripts and styles."""
    robot.put_catalog(example_catalog)
    for path in ["/", "/objects/plane_45_deg", "/draw/plane_45_deg.slope"]:
        html = client.get(path).get_data(as_text=True)
        assert "<style" not in html
        assert " style=" not in html
        assert " onclick=" not in html
        for chunk in html.split("<script")[1:]:
            assert 'src="' in chunk.split(">")[0] or 'type="application/json"' in chunk.split(">")[0]


def test_create_app_twice_on_same_database(tmp_path):
    config = {"DB_PATH": str(tmp_path / "twice.sqlite3"), "DEV_SEED_CATALOG": False}
    create_app(config)
    create_app(config)
