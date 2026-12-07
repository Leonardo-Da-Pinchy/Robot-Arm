"""M3: catalog storage and the selection screen."""

import copy

from conftest import START, submit


def test_no_catalog_yet(client):
    html = client.get("/").get_data(as_text=True)
    assert "hasn't told us which surfaces" in html
    assert "Robot not connected yet" in html


def test_selection_shows_only_enabled_patches(client, robot, example_catalog):
    assert robot.put_catalog(example_catalog).status_code == 204
    html = client.get("/").get_data(as_text=True)
    assert "/objects/plane_45_deg" in html
    assert "/objects/cube" not in html  # every cube face is disabled
    assert "Not available yet: Cube, Cylinder, Quarter pipe." in html

    faces = client.get("/objects/plane_45_deg").get_data(as_text=True)
    assert "/draw/plane_45_deg.slope" in faces
    assert "Sloped face" in faces
    assert "50 × 50 mm" in faces
    assert "Air drawing" in faces  # contact_qualified is false
    assert "<svg" in faces  # preview picture


def test_disabled_patches_cannot_be_chosen(client, robot, example_catalog):
    robot.put_catalog(example_catalog)
    assert client.get("/objects/cube").status_code == 404
    assert client.get("/draw/cube.front").status_code == 404
    assert client.get("/draw/nope.nothing").status_code == 404
    response = submit(client, patch_id="cube.front", canvas_px=[600, 600])
    assert response.status_code == 409
    assert response.get_json()["error"] == "patch_unavailable"


def test_contact_qualified_patch_has_no_air_label(client, robot, example_catalog):
    catalog = copy.deepcopy(example_catalog)
    catalog["catalog_version"] = "s-a1b6143428f62f28"
    catalog["patches"][0]["contact_qualified"] = True
    robot.put_catalog(catalog)
    assert "Air drawing" not in client.get("/objects/plane_45_deg").get_data(as_text=True)


def test_curved_patch_preview(client, robot, example_catalog):
    catalog = copy.deepcopy(example_catalog)
    catalog["catalog_version"] = "s-0000000000000001"
    for patch in catalog["patches"]:
        patch["enabled"] = True
    robot.put_catalog(catalog)
    html = client.get("/objects/cylinder").get_data(as_text=True)
    assert "Convex curve, radius 35 mm" in html
    assert "45 × 45 mm" in html
    assert client.get("/draw/quarter_pipe.curve").status_code == 200


def test_old_catalog_version_is_refused(client, ready, example_catalog):
    catalog = copy.deepcopy(example_catalog)
    catalog["catalog_version"] = "s-a1b6143428f62f28"
    assert ready.put_catalog(catalog).status_code == 204
    response = submit(client, catalog_version="2026-12-06.1")
    assert response.status_code == 409
    assert response.get_json()["error"] == "catalog_changed"
    assert "Reload" in response.get_json()["message"]


def test_invalid_catalog_is_rejected_with_errors(robot, example_catalog):
    catalog = copy.deepcopy(example_catalog)
    del catalog["patches"][0]["enabled"]
    response = robot.put_catalog(catalog)
    assert response.status_code == 422
    assert any("'enabled' is a required property" in e for e in response.get_json()["errors"])


def test_same_version_different_contents_is_rejected(robot, example_catalog):
    assert robot.put_catalog(example_catalog).status_code == 204
    assert robot.put_catalog(example_catalog).status_code == 204  # same again is fine
    changed = copy.deepcopy(example_catalog)
    changed["patches"][1]["enabled"] = True
    response = robot.put_catalog(changed)
    assert response.status_code == 422
    assert "change catalog_version" in response.get_json()["errors"][0]


def test_new_catalog_cancels_queued_jobs_for_the_old_one(client, ready, example_catalog):
    job_id = submit(client).get_json()["job_id"]
    catalog = copy.deepcopy(example_catalog)
    catalog["catalog_version"] = "s-a1b6143428f62f28"
    ready.put_catalog(catalog)
    ready.heartbeat(catalog_version="s-a1b6143428f62f28")
    assert ready.next().status_code == 204
    with client.application.app_context():
        from app.db import get_db

        state = get_db().execute("SELECT state FROM jobs WHERE job_id = %s", (job_id,)).fetchone()["state"]
    assert state == "cancelled"


def test_robot_badge_online_then_offline(client, robot, clock):
    robot.heartbeat()
    assert "Robot online (mock session)" in client.get("/").get_data(as_text=True)
    status = client.get("/api/status").get_json()
    assert status["robot"]["online"] is True
    clock.advance(29)
    assert client.get("/api/status").get_json()["robot"]["online"] is True
    clock.advance(2)
    status = client.get("/api/status").get_json()
    assert status["robot"]["online"] is False
    assert status["robot"]["seconds_since_heartbeat"] == 31
    assert "Robot offline" in client.get("/").get_data(as_text=True)


def test_dev_seed_catalog(make_app, monkeypatch):
    app = make_app(DEV_SEED_CATALOG=True)
    html = app.test_client().get("/").get_data(as_text=True)
    assert "/objects/plane_45_deg" in html


def test_dev_seed_does_not_replace_robot_catalog(make_app, example_catalog):
    app = make_app()
    with app.app_context():
        from app.catalog import get_catalog, store_catalog
        from app.db import get_db, transaction

        catalog = copy.deepcopy(example_catalog)
        catalog["catalog_version"] = "s-a1b6143428f62f28"
        with transaction():
            store_catalog(get_db(), catalog, START)
    app = make_app(DEV_SEED_CATALOG=True)
    with app.app_context():
        assert get_catalog()["catalog_version"] == "s-a1b6143428f62f28"
