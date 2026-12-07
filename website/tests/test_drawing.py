"""M5: the drawing processor, as pure functions."""

import math

import pytest

from app import drawing, jobs
from conftest import drawing_payload

EXTENT = [50, 50]
CANVAS = (600, 600)


def test_px_to_mm_corners_and_centre():
    assert drawing.px_to_mm((300, 300), CANVAS, EXTENT) == (0.0, 0.0)
    assert drawing.px_to_mm((0, 0), CANVAS, EXTENT) == (-25.0, 25.0)  # top left: u left, v up
    assert drawing.px_to_mm((600, 600), CANVAS, EXTENT) == (25.0, -25.0)
    assert drawing.px_to_mm((450, 300), CANVAS, EXTENT) == (12.5, 0.0)


def test_px_to_mm_non_square():
    assert drawing.px_to_mm((0, 0), (600, 495), [84.85, 70]) == pytest.approx((-42.425, 35.0))


def test_clamp_to_patch():
    assert drawing.clamp_to_patch((30.0, -40.0), EXTENT) == (25.0, -25.0)
    assert drawing.clamp_to_patch((3.0, 4.0), EXTENT) == (3.0, 4.0)


def test_aspect_check():
    assert drawing.aspect_matches((600, 600), [50, 50])
    assert drawing.aspect_matches((600, 595), [50, 50])  # 0.84 % off
    assert not drawing.aspect_matches((600, 400), [50, 50])
    assert drawing.aspect_matches((600, 495), [84.85, 70])


def test_aspect_mismatch_is_refused():
    with pytest.raises(drawing.DrawingError) as info:
        drawing.process_drawing([[[1, 1]]], (600, 400), EXTENT)
    assert info.value.code == "aspect_mismatch"


@pytest.mark.parametrize("extent", [[50, 50], [45, 45], [84.85, 70], [70, 84.85], [200, 10], [10, 200], [1, 1]])
def test_canvas_size_matches_patch_aspect(extent):
    w, h = drawing.canvas_size_for(extent)
    assert 1 <= w <= 4096 and 1 <= h <= 4096
    assert drawing.aspect_matches((w, h), extent)


def test_simplify_straight_line_keeps_ends():
    line = [(float(i), 0.001 * (i % 2)) for i in range(50)]
    assert drawing.simplify_rdp(line, 0.3) == [line[0], line[-1]]


def test_simplify_keeps_corners():
    corner = [(float(i), 0.0) for i in range(11)] + [(10.0, float(j)) for j in range(1, 11)]
    assert drawing.simplify_rdp(corner, 0.3) == [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]


def test_simplify_error_within_tolerance():
    circle = [(10 * math.cos(t / 100 * 2 * math.pi), 10 * math.sin(t / 100 * 2 * math.pi)) for t in range(101)]
    simplified = drawing.simplify_rdp(circle, 0.3)
    assert 10 < len(simplified) < len(circle)
    for point in circle:
        nearest = min(
            drawing._segment_distance(point, a, b) for a, b in zip(simplified, simplified[1:])
        )
        assert nearest <= 0.3 + 1e-9


def test_simplify_closed_stroke():
    square = [(0.0, 0.0), (5.0, 0.0), (5.0, 5.0), (0.0, 5.0), (0.0, 0.0)]
    assert drawing.simplify_rdp(square, 0.3) == square


def test_min_spacing():
    points = [(0.0, 0.0), (0.1, 0.0), (0.25, 0.0), (0.3, 0.0), (1.0, 0.0)]
    assert drawing.drop_close_points(points, 0.2) == [(0.0, 0.0), (0.25, 0.0), (1.0, 0.0)]


def test_min_spacing_keeps_true_end():
    points = [(0.0, 0.0), (1.0, 0.0), (1.1, 0.0)]
    assert drawing.drop_close_points(points, 0.2) == [(0.0, 0.0), (1.1, 0.0)]


def test_rounding_stays_inside_patch():
    extent = [84.85, 70]
    u, v = drawing.round_point((42.425, -35.0), extent)
    assert u <= 42.425 and u == 42.42
    assert v == -35.0
    assert drawing.round_point((-0.001, 0.004), EXTENT) == (0.0, 0.0)
    assert math.copysign(1, drawing.round_point((-0.001, 0.0), EXTENT)[0]) == 1  # no -0.0


def test_tap_becomes_a_dot():
    assert drawing.process_stroke([[300, 300]], CANVAS, EXTENT) == [[[0.0, 0.0]]]
    # A wobble smaller than 0.2 mm is still a dot.
    assert drawing.process_stroke([[300, 300], [301, 300], [300, 301]], CANVAS, EXTENT) == [[[0.0, 0.0]]]


def test_split_long_strokes():
    points = list(range(160))
    pieces = drawing.split_stroke(points, 80)
    assert [len(p) for p in pieces] == [80, 80, 2]
    assert pieces[0][-1] == pieces[1][0] and pieces[1][-1] == pieces[2][0]
    assert drawing.split_stroke(points[:80], 80) == [points[:80]]
    assert [len(p) for p in drawing.split_stroke(list(range(159)), 80)] == [80, 80]


def test_long_wiggly_stroke_is_split_and_valid():
    # A zigzag RDP can't simplify: 300 corners.
    raw = [[20 + i * 1.8, 100 if i % 2 else 140] for i in range(300)]
    result = drawing.process_stroke(raw, CANVAS, EXTENT)
    assert len(result) == 4
    assert all(len(piece) <= 80 for piece in result)
    for a, b in zip(result, result[1:]):
        assert a[-1] == b[0]


def test_process_drawing_output_is_a_valid_job(example_catalog):
    payload = drawing_payload()
    processed = drawing.process_drawing(payload["strokes"], tuple(payload["canvas_px"]), EXTENT)
    for stroke in processed.strokes:
        for u, v in stroke:
            assert abs(u) <= 25 and abs(v) <= 25
            assert round(u, 2) == u and round(v, 2) == v
        for a, b in zip(stroke, stroke[1:]):
            assert math.dist(a, b) >= 0.2
    assert processed.stats == jobs.compute_stats(processed.strokes)
    assert processed.stats["stroke_count"] == 4
    assert processed.strokes[3] == [[0.0, 0.0]]  # the tap
    job = jobs.build_job(
        job_id="dj_test", created_at="2026-12-06T21:00:00Z", title="t",
        patch=jobs.find_patch(example_catalog, "plane_45_deg.slope"),
        catalog_version=example_catalog["catalog_version"], strokes=processed.strokes, canvas_px=[600, 600],
        simplify_tolerance_mm=0.3, min_point_spacing_mm=0.2,
    )
    assert jobs.validate_job(job, example_catalog) == []


def test_points_outside_canvas_are_clamped():
    result = drawing.process_stroke([[-50, -50], [700, 700]], CANVAS, EXTENT)
    assert result == [[[-25.0, 25.0], [25.0, -25.0]]]


def test_stats():
    strokes = [[[0.0, 0.0], [3.0, 4.0]], [[6.0, 8.0]], [[6.0, 8.0], [6.0, 9.0]]]
    assert jobs.compute_stats(strokes) == {
        "stroke_count": 3, "point_count": 5, "draw_length_mm": 6.0, "travel_length_mm": 5.0,
    }


def test_limits():
    many = drawing.Processed(strokes=[], stats={"stroke_count": 201, "point_count": 2001}, draw_length_mm=3000.5)
    errors = drawing.limit_errors(many)
    assert len(errors) == 3
    assert "Too many strokes" in errors[0] and "Too many points" in errors[1] and "Too much drawing" in errors[2]
    ok = drawing.Processed(strokes=[], stats={"stroke_count": 200, "point_count": 2000}, draw_length_mm=3000.0)
    assert drawing.limit_errors(ok) == []


def test_parse_submission_accepts_the_canvas_payload():
    submission = drawing.parse_submission(drawing_payload(title="  My\tdrawing\n "))
    assert submission.title == "My drawing"
    assert submission.canvas_px == (600, 600)


@pytest.mark.parametrize("change,expected", [
    ({"strokes": []}, "Draw something"),
    ({"strokes": [[]]}, "non-empty list"),
    ({"strokes": [[[1, "x"]]]}, "finite numbers"),
    ({"strokes": [[[1, True]]]}, "finite numbers"),
    ({"strokes": [[[1, float("nan")]]]}, "finite numbers"),
    ({"strokes": [[[1, 1]]] * 201}, "Too many strokes"),
    ({"strokes": [[[1, 1]] * 5001]}, "at most 5000 per stroke"),
    ({"canvas_px": [600]}, "canvas_px"),
    ({"canvas_px": [0, 600]}, "canvas_px"),
    ({"canvas_px": [600.5, 600]}, "canvas_px"),
    ({"title": "x" * 81}, "at most 80 characters"),
    ({"title": 5}, "title"),
    ({"patch_id": None}, "patch_id"),
])
def test_parse_submission_rejects_bad_input(change, expected):
    with pytest.raises(drawing.DrawingError) as info:
        drawing.parse_submission(drawing_payload(**change))
    assert any(expected in error for error in info.value.errors), info.value.errors


def test_parse_submission_rejects_unknown_fields():
    with pytest.raises(drawing.DrawingError) as info:
        drawing.parse_submission(drawing_payload(author="me"))
    assert info.value.code == "bad_request"


def test_title_defaults_and_cleaning():
    assert drawing.clean_title("") == drawing.DEFAULT_TITLE
    assert drawing.clean_title(None) == drawing.DEFAULT_TITLE
    assert drawing.clean_title("a\x00b\ud800c") == "a bc"
    assert drawing.clean_title("Café ✏️") == "Café ✏️"
