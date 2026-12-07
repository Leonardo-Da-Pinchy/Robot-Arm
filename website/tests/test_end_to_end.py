"""End to end: a visitor submits a drawing; tools/fake_robot.py takes it to the end."""

import pytest

from conftest import submit
from tools.fake_robot import FakeRobot


class FlaskTransport:
    """The fake robot's transport, over the Flask test client instead of urllib."""

    def __init__(self, client, token):
        self.client = client
        self.token = token

    def request(self, method, path, body=None):
        response = self.client.open(path, method=method, json=body,
                                    headers={"Authorization": f"Bearer {self.token}"})
        return response.status_code, response.get_json(silent=True) if response.data else None


@pytest.fixture
def fake_robot(client, robot_token, example_catalog):
    def factory(**options):
        return FakeRobot(FlaskTransport(client, robot_token), example_catalog, sleep=lambda s: None,
                         log=lambda *a: None, **options)
    return factory


def status_of(client, response):
    url = response.get_json()["status_url"]
    job_id = response.get_json()["job_id"]
    key = url.split("key=")[1]
    return lambda: client.get(f"/api/jobs/{job_id}", headers={"X-Job-Key": key}).get_json()


def test_drawing_goes_from_canvas_to_completed(client, fake_robot):
    robot = fake_robot(parts=2)
    robot.put_catalog()
    robot.heartbeat()
    response = submit(client)
    assert response.status_code == 201
    status = status_of(client, response)
    assert status()["state"] == "queued"

    assert robot.run(max_jobs=1) == ["completed"]

    final = status()
    assert final["state"] == "completed" and final["terminal"]
    assert (final["part"], final["parts"], final["progress"]) == (2, 2, 1)
    assert [e["state"] for e in final["events"]] == [
        "queued", "delivered", "received", "converted", "awaiting_operator",
        "planning", "executing", "awaiting_operator", "planning", "executing", "completed",
    ]
    page = client.get(response.get_json()["status_url"]).get_data(as_text=True)
    assert "Completed" in page


def test_visitor_cancels_while_the_job_waits_for_the_operator(client, fake_robot):
    holder = {}

    def on_state(job_id, state):
        if state == "awaiting_operator" and "cancelled" not in holder:
            holder["cancelled"] = client.post(f"/api/jobs/{job_id}/cancel", json={"key": holder["key"]}).status_code

    robot = fake_robot(on_state=on_state)
    robot.put_catalog()
    robot.heartbeat()
    response = submit(client)
    holder["key"] = response.get_json()["status_url"].split("key=")[1]

    assert robot.run(max_jobs=1) == ["cancelled"]
    assert holder["cancelled"] == 200
    final = status_of(client, response)()
    assert final["state"] == "cancelled"
    assert final["events"][-1]["source"] == "robot"  # the robot's confirmation
    assert robot.heartbeat() == set()  # no longer relayed


@pytest.mark.parametrize("outcome,state", [("reject", "rejected"), ("skip", "skipped"), ("plan_fail", "failed")])
def test_other_outcomes(client, fake_robot, outcome, state):
    robot = fake_robot(outcome=outcome, parts=1)
    robot.put_catalog()
    robot.heartbeat()
    response = submit(client)
    assert robot.run(max_jobs=1) == [state]
    assert status_of(client, response)()["state"] == state


def test_fake_robot_rejects_a_job_for_another_catalog(client, fake_robot, example_catalog):
    robot = fake_robot()
    robot.put_catalog()
    robot.heartbeat()
    response = submit(client)
    robot.catalog = dict(example_catalog, catalog_version="s-other")  # robot changed setup, server not told
    lease = robot.poll()
    assert robot.run_job(lease) == "rejected"
    assert status_of(client, response)()["events"][-1]["detail"] == "catalog_version mismatch"
