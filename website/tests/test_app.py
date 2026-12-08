"""M1: app factory, config and database."""

from app.db import get_db

from app import create_app
from app.config import load_config


def test_config_comes_from_environment(monkeypatch, tmp_path):
    monkeypatch.setenv("DATABASE_URL", "postgresql://test/db")
    monkeypatch.setenv("PINCHY_QUEUE_CAP", "7")
    monkeypatch.setenv("PINCHY_DEV_SEED_CATALOG", "yes")
    config = load_config()
    assert config["DATABASE_URL"] == "postgresql://test/db"
    assert config["QUEUE_CAP"] == 7
    assert config["DEV_SEED_CATALOG"] is True


def test_one_proxy_is_trusted_on_vercel(monkeypatch):
    monkeypatch.delenv("PINCHY_TRUST_PROXY_HOPS", raising=False)
    monkeypatch.delenv("VERCEL", raising=False)
    assert load_config()["TRUST_PROXY_HOPS"] == 0
    monkeypatch.setenv("VERCEL", "1")
    assert load_config()["TRUST_PROXY_HOPS"] == 1
    monkeypatch.setenv("PINCHY_TRUST_PROXY_HOPS", "2")
    assert load_config()["TRUST_PROXY_HOPS"] == 2


def test_seeding_is_off_by_default(monkeypatch):
    monkeypatch.delenv("PINCHY_DEV_SEED_CATALOG", raising=False)
    assert load_config()["DEV_SEED_CATALOG"] is False


def test_database_tables_are_created(app):
    with app.app_context():
        tables = {r["tablename"] for r in get_db().execute("SELECT tablename FROM pg_tables WHERE schemaname = current_schema()")}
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


def test_create_app_twice_on_same_database(database_url):
    config = {"DATABASE_URL": database_url, "DEV_SEED_CATALOG": False}
    create_app(config)
    create_app(config)
