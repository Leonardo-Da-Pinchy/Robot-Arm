"""M2: drawing_job v1 builder and validator, golden tests."""

import copy
import json

import pytest

from app import jobs
from conftest import INTERFACE_DIR, WEBSITE_DIR

SCHEMAS = ["drawing_job.v1.schema.json", "surface_catalog.v1.schema.json"]


@pytest.mark.parametrize("name", SCHEMAS)
def test_vendored_schemas_are_byte_identical(name):
    shared = INTERFACE_DIR / name
    if not shared.exists():
        pytest.skip("interfaces/ is not part of this checkout")
    assert (WEBSITE_DIR / "app" / "schemas" / name).read_bytes() == shared.read_bytes()


def test_example_job_is_valid(example_job, example_catalog):
    assert jobs.validate_job(example_job) == []
    assert jobs.validate_job(example_job, example_catalog) == []


def test_example_catalog_is_valid(example_catalog):
    assert jobs.validate_catalog(example_catalog) == []


def test_example_hash_matches_canonical_json(example_job):
    assert jobs.content_sha256(example_job) == example_job["content_sha256"]


def test_example_stats_match(example_job):
    assert jobs.compute_stats(example_job["strokes"]) == example_job["stats"]


def test_canonical_json_has_no_whitespace_and_sorted_keys():
    assert jobs.canonical_json({"b": 1, "a": [1.5, "é"]}) == '{"a":[1.5,"é"],"b":1}'


def build(example_catalog, strokes=None, **overrides):
    patch = jobs.find_patch(example_catalog, "plane_45_deg.slope")
    arguments = dict(
        job_id="dj_20261206_abcdef123456",
        created_at="2026-12-06T21:04:11Z",
        title="Test",
        patch=patch,
        catalog_version=example_catalog["catalog_version"],
        strokes=strokes or [[[-12.0, 8.0], [-12.0, 4.0]], [[0.0, 0.0]]],
        canvas_px=[600, 600],
        simplify_tolerance_mm=0.3,
        min_point_spacing_mm=0.2,
    )
    arguments.update(overrides)
    return jobs.build_job(**arguments)


def test_built_job_is_valid(example_catalog):
    job = build(example_catalog)
    assert jobs.validate_job(job, example_catalog) == []
    assert job["stats"] == {"stroke_count": 2, "point_count": 3, "draw_length_mm": 4.0, "travel_length_mm": 12.6}


def test_job_id_format():
    job_id = jobs.new_job_id(1796594400.0)
    assert job_id.startswith("dj_2026")
    assert len(job_id) == len("dj_20261206_") + 12


def rehash(job):
    job["content_sha256"] = jobs.content_sha256(job)
    return job


def restat(job):
    job["stats"] = jobs.compute_stats(job["strokes"])
    return rehash(job)


def _broken_jobs():
    """(name, change to the example job, words the error must contain)."""

    def drop_field(job):
        del job["tool"]
        return rehash(job)

    def unknown_field(job):
        job["speed_mm_s"] = 50
        return rehash(job)

    def wrong_version(job):
        job["version"] = 2
        return rehash(job)

    def robot_coordinates(job):
        job["target"]["base_link_xyz"] = [0.2, 0.0, 0.1]
        return rehash(job)

    def out_of_bounds(job):
        job["strokes"][0][0] = [25.5, 8.0]
        return restat(job)

    def too_many_decimals(job):
        job["strokes"][0][0] = [-12.0001, 8.0]
        return restat(job)

    def repeated_point(job):
        job["strokes"][0] = [[-12.0, 8.0], [-12.0, 8.0], [-12.0, 4.0]]
        return restat(job)

    def too_close(job):
        job["strokes"][0] = [[-12.0, 8.0], [-12.0, 7.9], [-12.0, 4.0]]
        return restat(job)

    def too_long(job):
        zigzag = [[-24.0 if i % 2 == 0 else 24.0, round(-24.0 + i * 0.6, 1)] for i in range(80)]
        job["strokes"] = [zigzag] * 2
        job = restat(job)
        job["stats"]["draw_length_mm"] = 2999.0  # the schema's cap, to reach the extra check
        return rehash(job)

    def stats_wrong(job):
        job["stats"]["draw_length_mm"] = 50.0
        return rehash(job)

    def point_count_wrong(job):
        job["stats"]["point_count"] = 11
        return rehash(job)

    def hash_wrong(job):
        job["title"] = "Changed after hashing"
        return job

    def mismatched_target(job):
        job["target"]["face"] = "top"
        return rehash(job)

    def too_many_points_in_stroke(job):
        job["strokes"] = [[[-20.0 + i * 0.25, 0.0] for i in range(81)]]
        return restat(job)

    def empty_strokes(job):
        job["strokes"] = []
        return rehash(job)

    def bad_timestamp(job):
        job["created_at"] = "2026-12-06 21:04:11"
        return rehash(job)

    def oversized(job):
        job["strokes"] = [[[0.0, 0.0]]] * 30000
        return restat(job)

    return [
        ("missing field", drop_field, "'tool' is a required property"),
        ("unknown field", unknown_field, "Additional properties are not allowed"),
        ("wrong version", wrong_version, "job.version"),
        ("robot coordinates", robot_coordinates, "job.target"),
        ("outside the patch", out_of_bounds, "outside the patch"),
        ("too many decimals", too_many_decimals, "more than 3 decimal places"),
        ("repeated point", repeated_point, "from the previous point"),
        ("points too close", too_close, "the minimum is 0.2 mm"),
        ("too long", too_long, "drawn length"),
        ("stats wrong", stats_wrong, "stats.draw_length_mm"),
        ("point count wrong", point_count_wrong, "stats.point_count"),
        ("hash wrong", hash_wrong, "content_sha256"),
        ("target mismatch", mismatched_target, "does not match object"),
        ("stroke over 80 points", too_many_points_in_stroke, "job.strokes[0]: has 81 items; at most 80 allowed"),
        ("no strokes", empty_strokes, "job.strokes: has 0 items; at least 1 allowed"),
        ("bad timestamp", bad_timestamp, "job.created_at"),
        ("over 256 KiB", oversized, "256 KiB"),
    ]


@pytest.mark.parametrize("name,change,expected", _broken_jobs(), ids=[case[0] for case in _broken_jobs()])
def test_broken_jobs_fail_with_clear_reasons(example_job, example_catalog, name, change, expected):
    job = change(copy.deepcopy(example_job))
    errors = jobs.validate_job(job, example_catalog)
    assert errors, name
    assert any(expected in error for error in errors), errors


def test_catalog_checks(example_job, example_catalog):
    catalog = copy.deepcopy(example_catalog)
    catalog["catalog_version"] = "s-a1b6143428f62f28"
    assert "not the current catalog" in jobs.validate_job(example_job, catalog)[0]

    catalog = copy.deepcopy(example_catalog)
    catalog["patches"][0]["enabled"] = False
    assert any("not enabled" in e for e in jobs.validate_job(example_job, catalog))

    catalog = copy.deepcopy(example_catalog)
    catalog["patches"][0]["extent_mm"] = [40, 50]
    assert any("extent_mm" in e for e in jobs.validate_job(example_job, catalog))

    catalog = copy.deepcopy(example_catalog)
    catalog["patches"] = catalog["patches"][1:]
    assert any("not in the catalog" in e for e in jobs.validate_job(example_job, catalog))


def test_not_an_object():
    assert jobs.validate_job([]) == ["job: must be a JSON object"]


def test_float_json_round_trip_keeps_hash(example_catalog):
    """The robot re-serializes what it receives; the hash must survive."""
    job = build(example_catalog, strokes=[[[0.1, 0.2], [12.35, -7.01], [-24.99, 24.99]]])
    received = json.loads(json.dumps(job))
    assert jobs.validate_job(received, example_catalog) == []


def test_broken_catalogs(example_catalog):
    catalog = copy.deepcopy(example_catalog)
    catalog["patches"].append(copy.deepcopy(catalog["patches"][0]))
    assert any("more than once" in e for e in jobs.validate_catalog(catalog))

    catalog = copy.deepcopy(example_catalog)
    catalog["patches"][0]["patch_id"] = "plane_45_deg.front"
    assert any("must be object.face" in e for e in jobs.validate_catalog(catalog))

    catalog = copy.deepcopy(example_catalog)
    catalog["patches"][0]["surface"] = {"kind": "cylinder_convex"}
    assert jobs.validate_catalog(catalog)


@pytest.mark.parametrize("current,new,effect", [
    ("delivered", "received", jobs.APPLY),
    ("received", "converted", jobs.APPLY),
    ("converted", "awaiting_operator", jobs.APPLY),
    ("awaiting_operator", "planning", jobs.APPLY),
    ("planning", "executing", jobs.APPLY),
    ("executing", "executing", jobs.APPLY),
    ("executing", "awaiting_operator", jobs.APPLY),
    ("executing", "completed", jobs.APPLY),
    ("awaiting_operator", "cancelled", jobs.APPLY),
    ("queued", "converted", jobs.REFUSE),
    ("received", "planning", jobs.REFUSE),
    ("completed", "executing", jobs.REFUSE),
    ("completed", "completed", jobs.REFUSE),
    ("awaiting_operator", "queued", jobs.REFUSE),
    ("cancelled", "cancelled", jobs.NOTE),
])
def test_robot_event_effects(current, new, effect):
    assert jobs.robot_event_effect(current, new, cancel_relay_open=False) == effect


def test_events_on_a_relayed_cancel():
    assert jobs.robot_event_effect("cancelled", "planning", True) == jobs.LATE_CANCEL
    assert jobs.robot_event_effect("cancelled", "planning", False) == jobs.REFUSE
    assert jobs.robot_event_effect("cancelled", "skipped", True) == jobs.NOTE
    assert jobs.robot_event_effect("cancelled", "converted", True) == jobs.REFUSE


def test_cancel_allowed():
    assert jobs.cancel_allowed("queued", False)
    assert jobs.cancel_allowed("awaiting_operator", False)
    assert not jobs.cancel_allowed("awaiting_operator", True)
    for state in ["delivered", "received", "converted", "planning", "executing", "completed", "cancelled"]:
        assert not jobs.cancel_allowed(state, False)
