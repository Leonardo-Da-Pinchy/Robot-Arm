"""M7: robot API under /api/robot/v1."""

import hashlib
import json

import pytest

from app import jobs
from app.db import get_db
from conftest import submit


def job_state(client, job_id):
    with client.application.app_context():
        return get_db().execute("SELECT state FROM jobs WHERE job_id = ?", (job_id,)).fetchone()["state"]


def robot_events(client, job_id):
    with client.application.app_context():
        rows = get_db().execute(
            "SELECT seq, state FROM job_events WHERE job_id = ? AND source = 'robot' ORDER BY id", (job_id,)
        )
        return [(row["seq"], row["state"]) for row in rows]


def take(robot, job_id):
    """Lease and ack a job, like the bridge does."""
    response = robot.next()
    assert response.status_code == 200
    lease = response.get_json()
    assert lease["job"]["job_id"] == job_id
    assert robot.ack(job_id, lease["lease_id"]).status_code == 204
    return lease


def to_awaiting_operator(robot, job_id, parts=2):
    take(robot, job_id)
    assert robot.event(job_id, "converted", parts=parts).status_code == 204
    assert robot.event(job_id, "awaiting_operator", part=1, parts=parts, progress=0).status_code == 204


# ----------------------------------------------------------------------------
# Token
# ----------------------------------------------------------------------------

ENDPOINTS = [
    ("put", "/api/robot/v1/catalog"),
    ("post", "/api/robot/v1/heartbeat"),
    ("get", "/api/robot/v1/jobs/next"),
    ("post", "/api/robot/v1/jobs/dj_x/ack"),
    ("post", "/api/robot/v1/jobs/dj_x/events"),
]


@pytest.mark.parametrize("method,path", ENDPOINTS)
def test_missing_or_wrong_token_is_refused(client, robot_token, method, path):
    call = getattr(client, method)
    for headers in [{}, {"Authorization": "Bearer wrong"}, {"Authorization": robot_token},
                    {"Authorization": "Basic " + robot_token}]:
        response = call(path, json={}, headers=headers)
        assert response.status_code == 401, headers
        assert response.headers["WWW-Authenticate"].startswith("Bearer")


def test_no_token_configured_refuses_everything(client):
    response = client.get("/api/robot/v1/jobs/next", headers={"Authorization": "Bearer anything"})
    assert response.status_code == 401


def test_token_hash_from_environment(make_app):
    token = "dev-token-for-local-tests"
    app = make_app(ROBOT_TOKEN_SHA256=hashlib.sha256(token.encode()).hexdigest().upper())
    client = app.test_client()
    assert client.get("/api/robot/v1/jobs/next", headers={"Authorization": f"Bearer {token}"}).status_code == 204
    assert client.get("/api/robot/v1/jobs/next", headers={"Authorization": "Bearer other"}).status_code == 401


def test_create_token_cli_rotates(app):
    runner = app.test_cli_runner()
    first = runner.invoke(args=["robot", "create-token"])
    assert first.exit_code == 0
    token1 = first.stdout.strip().splitlines()[0]
    second = runner.invoke(args=["robot", "create-token"])
    token2 = second.stdout.strip().splitlines()[0]
    assert token1 != token2 and len(token2) >= 40
    client = app.test_client()
    assert client.get("/api/robot/v1/jobs/next", headers={"Authorization": f"Bearer {token2}"}).status_code == 204
    assert client.get("/api/robot/v1/jobs/next", headers={"Authorization": f"Bearer {token1}"}).status_code == 401
    with app.app_context():
        stored = get_db().execute("SELECT token_sha256 FROM robot").fetchone()["token_sha256"]
    assert stored == hashlib.sha256(token2.encode()).hexdigest()


def test_robot_token_module(make_app, database, monkeypatch, capsys):
    from app.tools import robot_token

    monkeypatch.setenv("PINCHY_DB_PATH", database["DB_PATH"])
    monkeypatch.setenv("DATABASE_URL", database["DATABASE_URL"])
    monkeypatch.delenv("PINCHY_ROBOT_TOKEN_SHA256", raising=False)
    monkeypatch.delenv("PINCHY_DEV_SEED_CATALOG", raising=False)
    robot_token.main()
    token = capsys.readouterr().out.strip()
    app = make_app()
    response = app.test_client().get("/api/robot/v1/jobs/next", headers={"Authorization": f"Bearer {token}"})
    assert response.status_code == 204


# ----------------------------------------------------------------------------
# Heartbeat and catalog
# ----------------------------------------------------------------------------


def test_heartbeat_reply(robot, clock):
    response = robot.heartbeat()
    assert response.status_code == 200
    assert response.get_json() == {"server_time": "2026-12-06T21:00:00.000Z", "cancel_job_ids": []}


def test_heartbeat_validation(robot):
    response = robot.heartbeat(session="sim", inbox_count=-1)
    assert response.status_code == 422
    errors = response.get_json()["errors"]
    assert any("session" in e for e in errors) and any("inbox_count" in e for e in errors)
    assert robot.heartbeat(catalog_version=None, active_job_id="dj_x").status_code == 200
    assert robot.heartbeat(extra_field="ignored").status_code == 200
    bad = robot.client.post("/api/robot/v1/heartbeat", data="nope", headers=robot.headers(),
                            content_type="application/json")
    assert bad.status_code == 400


def test_catalog_put(robot, example_catalog):
    assert robot.put_catalog(example_catalog).status_code == 204


# ----------------------------------------------------------------------------
# Delivery and leases
# ----------------------------------------------------------------------------


def test_next_is_204_without_jobs_or_heartbeat(client, robot, example_catalog):
    robot.put_catalog(example_catalog)
    assert robot.next().status_code == 204
    robot.heartbeat()
    assert robot.next().status_code == 204


def test_no_delivery_before_a_heartbeat(client, robot, example_catalog):
    robot.put_catalog(example_catalog)
    job_id = submit(client).get_json()["job_id"]
    assert robot.next().status_code == 204
    robot.heartbeat()
    assert robot.next().get_json()["job"]["job_id"] == job_id


def test_lease_and_job(client, submitted, ready, example_catalog, clock):
    job_id, _ = submitted
    response = ready.next()
    assert response.status_code == 200
    lease = response.get_json()
    assert set(lease) == {"lease_id", "lease_expires_at", "job"}
    assert lease["lease_expires_at"] == "2026-12-06T21:01:00.000Z"
    assert jobs.validate_job(lease["job"], example_catalog) == []
    with client.application.app_context():
        stored = get_db().execute("SELECT job_json FROM jobs WHERE job_id = ?", (job_id,)).fetchone()["job_json"]
    assert jobs.canonical_json(lease["job"]) == stored
    assert job_state(client, job_id) == "delivered"
    assert ready.next().status_code == 204  # nothing else queued


def test_only_accepted_versions_and_current_catalog_are_delivered(client, submitted, ready):
    ready.heartbeat(accepts={"drawing_job": [2]})
    assert ready.next().status_code == 204
    ready.heartbeat(accepts={"drawing_job": []})
    assert ready.next().status_code == 204
    ready.heartbeat(catalog_version="s-a1b6143428f62f28")
    assert ready.next().status_code == 204
    ready.heartbeat(catalog_version=None)
    assert ready.next().status_code == 204
    ready.heartbeat()
    assert ready.next().status_code == 200


def test_jobs_are_delivered_oldest_first(client, ready, clock):
    first = submit(client, ip="198.51.100.1").get_json()["job_id"]
    clock.advance(1)
    second = submit(client, ip="198.51.100.2").get_json()["job_id"]
    assert ready.next().get_json()["job"]["job_id"] == first
    assert ready.next().get_json()["job"]["job_id"] == second


def test_lost_ack_means_redelivery_after_the_lease_expires(client, submitted, ready, clock):
    job_id, key = submitted
    first = ready.next().get_json()
    # The ack is lost. Before 60 s nothing else is offered.
    clock.advance(59)
    assert ready.next().status_code == 204
    clock.advance(2)
    second = ready.next().get_json()
    assert second["job"] == first["job"]
    assert second["lease_id"] != first["lease_id"]
    # The old lease is dead; the robot acks again with the new one.
    assert ready.ack(job_id, first["lease_id"]).status_code == 409
    assert ready.ack(job_id, second["lease_id"]).status_code == 204
    assert job_state(client, job_id) == "received"
    timeline = client.get(f"/api/jobs/{job_id}", headers={"X-Job-Key": key}).get_json()["events"]
    assert [e["state"] for e in timeline] == ["queued", "delivered", "queued", "delivered", "received"]
    assert "attempt 2" in timeline[3]["detail"]


def test_expired_lease_returns_job_to_queue(client, submitted, ready, clock):
    job_id, key = submitted
    lease = ready.next().get_json()
    clock.advance(60)
    response = ready.ack(job_id, lease["lease_id"])
    assert response.status_code == 409
    assert response.get_json()["error"] == "lease_expired"
    assert job_state(client, job_id) == "queued"
    status = client.get(f"/api/jobs/{job_id}", headers={"X-Job-Key": key}).get_json()
    assert status["state"] == "queued" and status["cancellable"]


def test_ack_is_idempotent_and_checked(client, submitted, ready):
    job_id, _ = submitted
    lease = ready.next().get_json()
    assert ready.ack(job_id, "ls_unknown").status_code == 409
    assert ready.ack("dj_other", lease["lease_id"]).status_code == 404
    assert ready.ack(job_id, lease["lease_id"]).status_code == 204
    assert ready.ack(job_id, lease["lease_id"]).status_code == 204  # repeat: reply was lost
    conflict = ready.ack(job_id, lease["lease_id"], result="rejected")
    assert conflict.status_code == 409
    bad = ready.client.post(f"/api/robot/v1/jobs/{job_id}/ack", json={"lease_id": lease["lease_id"],
                                                                      "result": "maybe"},
                            headers=ready.headers())
    assert bad.status_code == 422


def test_rejected_ack(client, submitted, ready):
    job_id, key = submitted
    lease = ready.next().get_json()
    assert ready.ack(job_id, lease["lease_id"], "rejected", "catalog_version mismatch").status_code == 204
    status = client.get(f"/api/jobs/{job_id}", headers={"X-Job-Key": key}).get_json()
    assert status["state"] == "rejected" and status["terminal"]
    assert status["events"][-1]["detail"] == "catalog_version mismatch"


# ----------------------------------------------------------------------------
# Events
# ----------------------------------------------------------------------------


def test_full_event_sequence(client, submitted, ready):
    job_id, key = submitted
    to_awaiting_operator(ready, job_id, parts=2)
    for state, fields in [
        ("planning", {"part": 1, "parts": 2, "progress": 0}),
        ("executing", {"part": 1, "parts": 2, "progress": 0}),
        ("awaiting_operator", {"part": 2, "parts": 2, "progress": 0.5}),
        ("planning", {"part": 2, "parts": 2, "progress": 0.5}),
        ("plan_failed", {"part": 2, "parts": 2, "detail": "IK failed at waypoint 12"}),
        ("awaiting_operator", {"part": 2, "parts": 2}),
        ("planning", {"part": 2, "parts": 2}),
        ("executing", {"part": 2, "parts": 2, "progress": 0.5}),
        ("completed", {"part": 2, "parts": 2, "progress": 1}),
    ]:
        assert ready.event(job_id, state, **fields).status_code == 204, state
    status = client.get(f"/api/jobs/{job_id}", headers={"X-Job-Key": key}).get_json()
    assert status["state"] == "completed" and status["terminal"]
    assert (status["part"], status["parts"], status["progress"]) == (2, 2, 1)
    assert any(e["detail"] == "IK failed at waypoint 12" for e in status["events"])


def test_duplicate_events_are_ignored(client, submitted, ready):
    job_id, _ = submitted
    take(ready, job_id)
    batch = [
        {"seq": 1, "at": "2026-12-06T21:00:01.000Z", "state": "converted", "detail": "", "parts": 1},
        {"seq": 2, "at": "2026-12-06T21:00:02.000Z", "state": "awaiting_operator", "detail": ""},
    ]
    assert ready.events(job_id, batch).status_code == 204
    assert ready.events(job_id, batch).status_code == 204  # retry of the same batch
    # Old seqs mixed with a new one: only the new one is stored.
    batch.append({"seq": 3, "at": "2026-12-06T21:00:03.000Z", "state": "planning", "detail": "", "part": 1})
    assert ready.events(job_id, batch).status_code == 204
    assert robot_events(client, job_id) == [(None, "received"), (1, "converted"), (2, "awaiting_operator"),
                                            (3, "planning")]


def test_invalid_transition_is_409_and_stores_nothing(client, submitted, ready):
    job_id, _ = submitted
    take(ready, job_id)
    batch = [
        {"seq": 1, "at": "2026-12-06T21:00:01.000Z", "state": "converted", "detail": ""},
        {"seq": 2, "at": "2026-12-06T21:00:02.000Z", "state": "completed", "detail": ""},
    ]
    response = ready.events(job_id, batch)
    assert response.status_code == 409
    body = response.get_json()
    assert body["error"] == "transition_not_allowed"
    assert body["seq"] == 2 and body["job_state"] == "received"
    assert "converted can't become completed" in body["message"]
    assert job_state(client, job_id) == "received"
    assert robot_events(client, job_id) == [(None, "received")]


def test_events_before_ack_are_refused(client, submitted, ready):
    job_id, _ = submitted
    assert ready.event(job_id, "converted").status_code == 409  # still queued
    ready.next()
    assert ready.event(job_id, "converted", seq=1).status_code == 409  # delivered, not acked


def test_numbers_beyond_a_database_integer_are_refused(client, submitted, ready):
    job_id, _ = submitted
    take(ready, job_id)
    for fields in ({"seq": 2**31}, {"seq": 1, "parts": 2**31}, {"seq": 1, "part": 2**63}):
        assert ready.event(job_id, "converted", **fields).status_code == 422, fields
    assert ready.event(job_id, "converted", seq=2**31 - 1, parts=2**31 - 1).status_code == 204
    assert robot_events(client, job_id)[-1] == (2**31 - 1, "converted")


def test_out_of_order_events(client, submitted, ready):
    job_id, _ = submitted
    take(ready, job_id)
    assert ready.event(job_id, "converted", seq=5).status_code == 204
    response = ready.event(job_id, "awaiting_operator", seq=4)
    assert response.status_code == 409
    assert response.get_json()["error"] == "out_of_order"


@pytest.mark.parametrize("event,expected", [
    ({"seq": 0}, "seq"),
    ({"state": "queued"}, "state"),
    ({"state": "delivered"}, "state"),
    ({"detail": "x" * 301}, "detail"),
    ({"progress": 1.5}, "progress"),
    ({"at": "yesterday"}, "at"),
    ({"part": 3, "parts": 2}, "part 3 is more than parts 2"),
])
def test_event_body_validation(client, submitted, ready, event, expected):
    job_id, _ = submitted
    take(ready, job_id)
    body = {"seq": 1, "at": "2026-12-06T21:00:01.123Z", "state": "converted", "detail": ""}
    body.update(event)
    response = ready.events(job_id, [body])
    assert response.status_code == 422
    assert any(expected in e for e in response.get_json()["errors"])


def test_events_for_unknown_job(ready):
    assert ready.event("dj_missing", "converted").status_code == 404


def test_optional_event_keys_may_be_omitted(client, submitted, ready):
    job_id, _ = submitted
    take(ready, job_id)
    response = ready.events(job_id, [{"seq": 1, "at": "2026-12-06T21:00:01.123Z", "state": "converted"}])
    assert response.status_code == 204


def test_rejected_after_conversion(client, submitted, ready):
    job_id, _ = submitted
    take(ready, job_id)
    assert ready.event(job_id, "rejected", detail="stroke 3 is out of reach").status_code == 204
    assert job_state(client, job_id) == "rejected"
    assert ready.event(job_id, "converted").status_code == 409


# ----------------------------------------------------------------------------
# Cancel relay
# ----------------------------------------------------------------------------


def cancel(client, job_id, key):
    return client.post(f"/api/jobs/{job_id}/cancel", json={"key": key})


def test_cancel_is_relayed_until_the_robot_confirms(client, submitted, ready):
    job_id, key = submitted
    to_awaiting_operator(ready, job_id)
    assert cancel(client, job_id, key).status_code == 200
    assert ready.heartbeat().get_json()["cancel_job_ids"] == [job_id]
    assert ready.heartbeat().get_json()["cancel_job_ids"] == [job_id]  # listed until confirmed
    assert ready.event(job_id, "cancelled", detail="Dropped from the inbox").status_code == 204
    assert ready.heartbeat().get_json()["cancel_job_ids"] == []
    assert job_state(client, job_id) == "cancelled"
    assert ready.event(job_id, "cancelled").status_code == 204  # repeated confirmation is harmless
    assert ready.event(job_id, "planning").status_code == 409  # confirmed: no going back


def test_cancel_that_arrives_after_work_started(client, submitted, ready):
    job_id, key = submitted
    to_awaiting_operator(ready, job_id, parts=1)
    assert cancel(client, job_id, key).status_code == 200
    # The operator pressed Plan before the robot saw the cancel.
    assert ready.event(job_id, "planning", part=1, parts=1).status_code == 204
    assert ready.heartbeat().get_json()["cancel_job_ids"] == []
    status = client.get(f"/api/jobs/{job_id}", headers={"X-Job-Key": key}).get_json()
    assert status["state"] == "planning"
    assert "after the operator had started" in status["events"][-2]["detail"]
    assert ready.event(job_id, "executing", part=1, parts=1).status_code == 204
    assert ready.event(job_id, "completed", part=1, parts=1, progress=1).status_code == 204


def test_robot_drops_cancelled_job_with_skip(client, submitted, ready):
    job_id, key = submitted
    to_awaiting_operator(ready, job_id)
    cancel(client, job_id, key)
    assert ready.event(job_id, "skipped").status_code == 204
    assert job_state(client, job_id) == "cancelled"
    assert ready.heartbeat().get_json()["cancel_job_ids"] == []


def test_undelivered_cancel_is_not_relayed(client, submitted, ready):
    job_id, key = submitted
    cancel(client, job_id, key)
    assert ready.heartbeat().get_json()["cancel_job_ids"] == []


def test_cancel_after_lost_ack_is_relayed(client, submitted, ready, clock):
    job_id, key = submitted
    ready.next()  # robot may have it; ack lost
    clock.advance(61)
    assert cancel(client, job_id, key).status_code == 200
    assert ready.heartbeat().get_json()["cancel_job_ids"] == [job_id]
    assert ready.next().status_code == 204  # cancelled jobs are not offered


def test_relay_stops_after_a_day(client, submitted, ready, clock):
    job_id, key = submitted
    to_awaiting_operator(ready, job_id)
    cancel(client, job_id, key)
    clock.advance(24 * 3600 + 1)
    assert ready.heartbeat().get_json()["cancel_job_ids"] == []


def test_no_cancel_once_the_operator_started(client, submitted, ready):
    job_id, key = submitted
    to_awaiting_operator(ready, job_id, parts=2)
    ready.event(job_id, "planning", part=1, parts=2)
    assert cancel(client, job_id, key).status_code == 409
    ready.event(job_id, "executing", part=1, parts=2)
    ready.event(job_id, "awaiting_operator", part=2, parts=2, progress=0.5)
    response = cancel(client, job_id, key)
    assert response.status_code == 409
    assert "operator has started" in response.get_json()["message"]
    status = client.get(f"/api/jobs/{job_id}", headers={"X-Job-Key": key}).get_json()
    assert status["cancellable"] is False


def test_robot_may_cancel_from_awaiting_operator(client, submitted, ready):
    job_id, _ = submitted
    to_awaiting_operator(ready, job_id)
    assert ready.event(job_id, "cancelled", detail="Operator removed it").status_code == 204
    assert job_state(client, job_id) == "cancelled"


def test_status_page_shows_parts_and_progress(client, submitted, ready):
    job_id, key = submitted
    to_awaiting_operator(ready, job_id, parts=3)
    ready.event(job_id, "planning", part=1, parts=3, progress=0)
    html = client.get(f"/jobs/{job_id}?key={key}").get_data(as_text=True)
    assert "Planning the arm&#39;s motion" in html or "Planning the arm's motion" in html
    assert "Part 1 of 3." in html
    data = client.get(f"/api/jobs/{job_id}", headers={"X-Job-Key": key}).get_json()
    assert json.dumps(data)  # serializable
    assert data["parts"] == 3


@pytest.mark.parametrize("token", ["NaN", "Infinity", "-Infinity"])
def test_non_finite_numbers_are_a_bad_request_not_a_crash(client, robot, example_catalog, token):
    catalog = json.loads(json.dumps(example_catalog))
    catalog["patches"][0]["extent_mm"][0] = 1234.5
    raw = json.dumps(catalog).replace("1234.5", token)
    response = client.put("/api/robot/v1/catalog", data=raw, content_type="application/json", headers=robot.headers())
    assert response.status_code == 400
    assert client.get("/api/status").status_code == 200


@pytest.mark.parametrize("events", [5, None, "x", [5], [{"seq": 1}]])
def test_malformed_events_are_a_422_not_a_crash(robot, ready, events):
    response = robot.client.post("/api/robot/v1/jobs/dj_20261206_abcdef123456/events", json={"events": events},
                                 headers=robot.headers())
    assert response.status_code == 422
