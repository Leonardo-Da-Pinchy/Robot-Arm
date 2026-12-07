"""M4-M6: canvas page, submit, status page, cancel link, request limits."""

import copy
import json
import re

from app import jobs
from app.db import get_db
from conftest import drawing_payload, submit


def stored_job(app, job_id):
    with app.app_context():
        row = get_db().execute("SELECT * FROM jobs WHERE job_id = %s", (job_id,)).fetchone()
        return dict(row) if row else None


def test_canvas_page_is_shaped_like_the_patch(client, robot, example_catalog):
    catalog = copy.deepcopy(example_catalog)
    catalog["catalog_version"] = "s-1"
    catalog["patches"][0]["extent_mm"] = [84.85, 70]
    robot.put_catalog(catalog)
    html = client.get("/draw/plane_45_deg.slope").get_data(as_text=True)
    config = json.loads(re.search(r'<script id="draw-config" type="application/json">(.*?)</script>', html).group(1))
    assert config["patch_id"] == "plane_45_deg.slope"
    assert config["catalog_version"] == "s-1"
    w, h = config["canvas_px"]
    assert (w, h) == (600, 495)
    assert f'width="{w}" height="{h}"' in html
    assert config["limits"]["points"] == 2000
    assert config["limits"]["draw_length_mm"] == 3000
    assert "Air drawing" in html


def test_submit_returns_private_link_and_valid_job(client, ready, example_catalog):
    response = submit(client)
    assert response.status_code == 201
    data = response.get_json()
    assert re.fullmatch(rf"/jobs/{data['job_id']}\?key=[A-Za-z0-9_-]{{32}}", data["status_url"])
    row = stored_job(client.application, data["job_id"])
    assert row["state"] == "queued"
    key = data["status_url"].split("key=")[1]
    assert key not in json.dumps(row)  # only the hash is stored
    job = json.loads(row["job_json"])
    assert jobs.validate_job(job, example_catalog) == []
    assert job["title"] == "Smiley"
    assert set(job) == {"format", "version", "job_id", "created_at", "title", "target", "extent_mm",
                        "strokes", "stats", "content_sha256"}
    assert job["stats"]["stroke_count"] == 4
    assert data["stats"] == job["stats"]


def test_job_stores_nothing_about_the_visitor(client, ready):
    job_id = submit(client, ip="203.0.113.99").get_json()["job_id"]
    row = stored_job(client.application, job_id)
    assert "203.0.113.99" not in json.dumps(row)
    with client.application.app_context():
        events = [dict(r) for r in get_db().execute("SELECT * FROM job_events")]
    assert "203.0.113.99" not in json.dumps(events)


def test_status_page_and_api(client, submitted):
    job_id, key = submitted
    page = client.get(f"/jobs/{job_id}?key={key}")
    assert page.status_code == 200
    html = page.get_data(as_text=True)
    assert "Waiting in the queue" in html
    assert "Position in the queue: 1." in html
    assert "<polyline" in html  # the drawing preview
    assert page.headers["Cache-Control"] == "no-store"

    status = client.get(f"/api/jobs/{job_id}", headers={"X-Job-Key": key}).get_json()
    assert status["state"] == "queued"
    assert status["cancellable"] is True
    assert status["queue_position"] == 1
    assert [e["state"] for e in status["events"]] == ["queued"]


def test_wrong_key_is_refused(client, submitted):
    job_id, key = submitted
    assert client.get(f"/jobs/{job_id}?key=wrong").status_code == 403
    assert client.get(f"/jobs/{job_id}").status_code == 403
    assert client.get(f"/api/jobs/{job_id}", headers={"X-Job-Key": "wrong"}).status_code == 403
    response = client.post(f"/api/jobs/{job_id}/cancel", json={"key": "wrong"})
    assert response.status_code == 403
    assert stored_job(client.application, job_id)["state"] == "queued"
    assert client.get(f"/jobs/dj_nope?key={key}").status_code == 404


def test_cancel_with_the_link(client, submitted):
    job_id, key = submitted
    response = client.post(f"/api/jobs/{job_id}/cancel", json={"key": key})
    assert response.status_code == 200
    assert response.get_json()["state"] == "cancelled"
    assert response.get_json()["cancellable"] is False
    again = client.post(f"/api/jobs/{job_id}/cancel", json={"key": key})
    assert again.status_code == 409
    assert "already cancelled" in again.get_json()["message"]


def test_cancel_refused_while_delivered(client, submitted, ready):
    job_id, key = submitted
    assert ready.next().status_code == 200
    response = client.post(f"/api/jobs/{job_id}/cancel", headers={"X-Job-Key": key})
    assert response.status_code == 409
    assert "picking up this job" in response.get_json()["message"]


def test_over_budget_drawing_is_refused(client, ready):
    # 250 separate taps: more strokes than the job format allows, but each
    # raw stroke is fine, so this reaches the processed-limit check.
    taps = [[[10 + (i % 25) * 20, 10 + (i // 25) * 20]] for i in range(200)]
    zigzag = [[[20 + i * 1.8, 100 if i % 2 else 140] for i in range(300)]]
    response = submit(client, strokes=taps[:199] + zigzag)
    assert response.status_code == 422
    data = response.get_json()
    assert data["error"] == "over_budget"
    assert "Too many strokes after processing" in data["message"]


def test_too_much_drawn_length_is_refused(client, ready):
    # Big zigzags across the whole canvas: about 4.6 m of line.
    strokes = [[[0 if i % 2 else 600, (i * 7 + s * 3) % 600] for i in range(80)] for s in range(2)]
    response = submit(client, strokes=strokes)
    assert response.status_code == 422
    assert "Too much drawing" in response.get_json()["message"]


def test_bad_input_messages(client, ready):
    assert client.post("/api/jobs", data="not json", content_type="application/json").status_code == 400
    response = submit(client, strokes=[])
    assert response.status_code == 422
    assert response.get_json()["message"] == "Draw something before submitting."
    response = submit(client, canvas_px=[600, 400])
    assert response.status_code == 422
    assert response.get_json()["error"] == "aspect_mismatch"


def test_no_catalog(client):
    response = submit(client)
    assert response.status_code == 503
    assert response.get_json()["error"] == "no_catalog"


# ----------------------------------------------------------------------------
# M6: request limits
# ----------------------------------------------------------------------------


def test_eleventh_submit_in_an_hour_is_refused(client, ready, clock):
    for _ in range(10):
        assert submit(client, ip="198.51.100.1").status_code == 201
        clock.advance(60)
    response = submit(client, ip="198.51.100.1")
    assert response.status_code == 429
    assert "10 drawings in the last hour" in response.get_json()["message"]
    assert int(response.headers["Retry-After"]) == 3600 - 600
    # Another address isn't affected.
    assert submit(client, ip="198.51.100.2").status_code == 201
    # An hour after the first submit, one slot frees up.
    clock.advance(3600 - 600 + 1)
    assert submit(client, ip="198.51.100.1").status_code == 201


def test_rate_limit_rows_are_purged_after_an_hour(client, ready, clock):
    submit(client, ip="198.51.100.1")
    clock.advance(3601)
    submit(client, ip="198.51.100.2")
    with client.application.app_context():
        ips = [row["ip"] for row in get_db().execute("SELECT ip FROM submit_log")]
    assert ips == ["198.51.100.2"]


def test_queue_cap(client, ready):
    client.application.config["QUEUE_CAP"] = 3
    for i in range(3):
        assert submit(client, ip=f"198.51.100.{i}").status_code == 201
    response = submit(client, ip="198.51.100.50")
    assert response.status_code == 503
    assert response.get_json()["error"] == "queue_full"
    assert "The queue is full (3 drawings" in response.get_json()["message"]
    assert "queue is full" in client.get("/draw/plane_45_deg.slope").get_data(as_text=True)


def test_queue_cap_counts_jobs_with_the_operator_but_not_running_ones(client, ready):
    client.application.config["QUEUE_CAP"] = 2
    first = submit(client, ip="198.51.100.1").get_json()["job_id"]
    lease = ready.next().get_json()
    ready.ack(first, lease["lease_id"])
    ready.event(first, "converted", parts=1)
    ready.event(first, "awaiting_operator", part=1, parts=1)
    assert submit(client, ip="198.51.100.2").status_code == 201
    assert submit(client, ip="198.51.100.3").status_code == 503  # 2 waiting
    ready.event(first, "planning", part=1, parts=1)
    assert submit(client, ip="198.51.100.3").status_code == 201


def test_body_over_1_mb_is_refused(client, ready):
    payload = json.dumps(drawing_payload(title="x" * (1024 * 1024)))
    response = client.post("/api/jobs", data=payload, content_type="application/json")
    assert response.status_code == 413
    assert response.get_json()["message"] == "The request is larger than the 1 MB limit."


def test_proxy_hops_use_forwarded_address(make_app, example_catalog):
    app = make_app(TRUST_PROXY_HOPS=1, SUBMIT_LIMIT_PER_HOUR=1)
    client = app.test_client()
    with app.app_context():
        from app.catalog import store_catalog
        from app.db import transaction

        with transaction():
            store_catalog(get_db(), example_catalog, 0)
    headers = {"X-Forwarded-For": "192.0.2.10"}
    assert client.post("/api/jobs", json=drawing_payload(), headers=headers).status_code == 201
    assert client.post("/api/jobs", json=drawing_payload(), headers=headers).status_code == 429
    other = {"X-Forwarded-For": "192.0.2.11"}
    assert client.post("/api/jobs", json=drawing_payload(), headers=other).status_code == 201


def test_reorder_controls_robot_delivery(client, ready, robot):
    first, second = (submit(client).get_json() for _ in range(2))
    key = lambda job: job["status_url"].split("key=")[1]
    body = {"direction": "up", "other": first["job_id"], "other_key": key(first)}
    url = "/api/jobs/" + second["job_id"] + "/move"
    response = client.post(url, json=body, headers={"X-Job-Key": key(second)})
    assert response.get_json() == {"position": 1, "other_position": 2}
    delivered = robot.next().get_json()
    assert delivered["job"]["job_id"] == second["job_id"]
