"""Canvas input -> millimetre strokes on a patch. Pure functions.

Pipeline for each raw stroke (PLAN.md section 2, "Drawing processor"):

1. px -> mm: ``u = (x/w - 1/2) * width``, ``v = (1/2 - y/h) * height``
2. clamp to the patch
3. drop jitter closer than 0.05 mm (keeps the RDP input small; far below the
   0.3 mm tolerance, so the result is the same)
4. simplify with Ramer-Douglas-Peucker, 0.3 mm
5. round to 0.01 mm, staying inside the patch
6. enforce 0.2 mm spacing (after rounding, so rounding can't break it); a
   stroke that collapses to one point is a tap and becomes a 1-point dot
7. split strokes over 80 points; the last point of one is the first of the next

Then stats and the job limits.
"""

import math
from dataclasses import dataclass

from . import jobs

SIMPLIFY_TOLERANCE_MM = 0.3
MIN_POINT_SPACING_MM = jobs.MIN_POINT_SPACING_MM
ROUND_DECIMALS = 2
ASPECT_TOLERANCE = 0.01
JITTER_MM = 0.05
# Margin so spacing survives float differences on the robot side.
SPACING_MARGIN_MM = 1e-6

# Limits on the raw request, before processing.
MAX_TITLE_CHARS = 80
MAX_CANVAS_PX = 4096
MAX_RAW_STROKES = jobs.MAX_STROKES
MAX_RAW_POINTS_PER_STROKE = 5000
MAX_RAW_POINTS = 20000

DEFAULT_TITLE = "Untitled drawing"
CANVAS_LONG_SIDE_PX = 600
CANVAS_SHORT_SIDE_MIN_PX = 120


class DrawingError(ValueError):
    """The drawing can't be accepted. ``errors`` holds one message per problem."""

    def __init__(self, errors, code="invalid_drawing"):
        if isinstance(errors, str):
            errors = [errors]
        super().__init__("; ".join(errors))
        self.errors = list(errors)
        self.code = code


@dataclass
class Submission:
    catalog_version: str
    patch_id: str
    title: str
    canvas_px: tuple
    strokes: list


@dataclass
class Processed:
    strokes: list
    stats: dict
    draw_length_mm: float


# --------------------------------------------------------------------------
# Input parsing
# --------------------------------------------------------------------------


def _is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def clean_title(raw):
    """Strip control characters and extra spaces. Empty -> the default title."""
    if raw is None:
        raw = ""
    if not isinstance(raw, str):
        raise DrawingError("title: must be text")
    kept = []
    for char in raw:
        code = ord(char)
        if 0xD800 <= code <= 0xDFFF:  # lone surrogates can't be encoded as UTF-8
            continue
        kept.append(" " if char.isspace() or code < 32 or 0x7F <= code < 0xA0 else char)
    title = " ".join("".join(kept).split())
    if not title:
        return DEFAULT_TITLE
    if len(title) > MAX_TITLE_CHARS:
        raise DrawingError(f"title: at most {MAX_TITLE_CHARS} characters (it has {len(title)})")
    return title


def parse_submission(payload):
    """Check the shape of the browser's JSON and return a ``Submission``.

    Expected: ``{"catalog_version", "patch_id", "title", "canvas_px": [w, h],
    "strokes": [[[x, y], ...], ...]}`` with x, y in canvas pixels.
    """
    if not isinstance(payload, dict):
        raise DrawingError("Send a JSON object.", code="bad_request")
    allowed = {"catalog_version", "patch_id", "title", "canvas_px", "strokes"}
    unknown = sorted(set(payload) - allowed)
    if unknown:
        raise DrawingError(f"Unknown fields: {', '.join(unknown)}", code="bad_request")

    errors = []
    catalog_version = payload.get("catalog_version")
    if not isinstance(catalog_version, str) or not catalog_version:
        errors.append("catalog_version: required text")
    patch_id = payload.get("patch_id")
    if not isinstance(patch_id, str) or not patch_id:
        errors.append("patch_id: required text")

    canvas_px = payload.get("canvas_px")
    if (
        not isinstance(canvas_px, list)
        or len(canvas_px) != 2
        or not all(isinstance(n, int) and not isinstance(n, bool) and 1 <= n <= MAX_CANVAS_PX for n in canvas_px)
    ):
        errors.append(f"canvas_px: must be [width, height], whole pixels from 1 to {MAX_CANVAS_PX}")
        canvas_px = None

    strokes = payload.get("strokes")
    if not isinstance(strokes, list):
        errors.append("strokes: must be a list of strokes")
        strokes = None
    elif not strokes:
        errors.append("Draw something before submitting.")
    elif len(strokes) > MAX_RAW_STROKES:
        errors.append(f"Too many strokes: {len(strokes)}. The limit is {MAX_RAW_STROKES}.")
    else:
        total = 0
        for index, stroke in enumerate(strokes):
            if not isinstance(stroke, list) or not stroke:
                errors.append(f"strokes[{index}]: must be a non-empty list of [x, y] points")
                continue
            if len(stroke) > MAX_RAW_POINTS_PER_STROKE:
                errors.append(
                    f"strokes[{index}]: {len(stroke)} points; at most {MAX_RAW_POINTS_PER_STROKE} per stroke"
                )
                continue
            total += len(stroke)
            for point in stroke:
                if not (isinstance(point, list) and len(point) == 2 and all(map(_is_number, point))):
                    errors.append(f"strokes[{index}]: every point must be [x, y] with finite numbers")
                    break
        if total > MAX_RAW_POINTS:
            errors.append(f"The drawing has {total} raw points; at most {MAX_RAW_POINTS} can be sent")

    try:
        title = clean_title(payload.get("title"))
    except DrawingError as exc:
        errors.extend(exc.errors)
        title = None

    if errors:
        raise DrawingError(errors)
    return Submission(catalog_version, patch_id, title, tuple(canvas_px), strokes)


# --------------------------------------------------------------------------
# Geometry
# --------------------------------------------------------------------------


def canvas_size_for(extent_mm, long_side=CANVAS_LONG_SIDE_PX):
    """Canvas size in px with the patch's aspect ratio (long side ``long_side``)."""
    ratio = extent_mm[0] / extent_mm[1]
    if ratio >= 1:
        h = max(CANVAS_SHORT_SIDE_MIN_PX, round(long_side / ratio))
        w = min(MAX_CANVAS_PX, round(h * ratio))
    else:
        w = max(CANVAS_SHORT_SIDE_MIN_PX, round(long_side * ratio))
        h = min(MAX_CANVAS_PX, round(w / ratio))
    return int(w), int(h)


def aspect_matches(canvas_px, extent_mm, tolerance=ASPECT_TOLERANCE):
    """True if ``w/h`` is within ``tolerance`` (relative) of ``width/height``."""
    w, h = canvas_px
    width, height = extent_mm
    return abs((w / h) / (width / height) - 1.0) <= tolerance


def px_to_mm(point, canvas_px, extent_mm):
    x, y = point
    w, h = canvas_px
    width, height = extent_mm
    return ((x / w - 0.5) * width, (0.5 - y / h) * height)


def clamp_to_patch(point, extent_mm):
    u, v = point
    half_w, half_h = extent_mm[0] / 2, extent_mm[1] / 2
    return (min(max(u, -half_w), half_w), min(max(v, -half_h), half_h))


def _round_inside(value, half, decimals):
    step = 10.0 ** -decimals
    rounded = round(value, decimals)
    if rounded > half:
        rounded = round(rounded - step, decimals)
    elif rounded < -half:
        rounded = round(rounded + step, decimals)
    return rounded + 0.0  # turns -0.0 into 0.0


def round_point(point, extent_mm, decimals=ROUND_DECIMALS):
    """Round to ``decimals`` places without leaving the patch."""
    return (
        _round_inside(point[0], extent_mm[0] / 2, decimals),
        _round_inside(point[1], extent_mm[1] / 2, decimals),
    )


def drop_close_points(points, min_distance, margin=0.0):
    """Keep points at least ``min_distance`` from the previous kept point.

    The stroke's real end point is kept when that doesn't break the spacing.
    """
    if not points:
        return []
    kept = [points[0]]
    for point in points[1:]:
        if math.dist(point, kept[-1]) >= min_distance + margin:
            kept.append(point)
    end = points[-1]
    if len(kept) >= 2 and kept[-1] != end and math.dist(kept[-2], end) >= min_distance + margin:
        kept[-1] = end
    return kept


def _segment_distance(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    length2 = dx * dx + dy * dy
    if length2 == 0.0:
        return math.dist(p, a)
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / length2))
    return math.dist(p, (ax + t * dx, ay + t * dy))


def simplify_rdp(points, tolerance):
    """Ramer-Douglas-Peucker, iterative. Keeps both end points.

    Distance is to the segment (not the infinite line), so closed strokes whose
    ends meet still simplify correctly.
    """
    n = len(points)
    if n < 3:
        return list(points)
    keep = [False] * n
    keep[0] = keep[-1] = True
    stack = [(0, n - 1)]
    while stack:
        start, end = stack.pop()
        a, b = points[start], points[end]
        worst, worst_index = -1.0, None
        for i in range(start + 1, end):
            d = _segment_distance(points[i], a, b)
            if d > worst:
                worst, worst_index = d, i
        if worst_index is not None and worst > tolerance:
            keep[worst_index] = True
            stack.append((start, worst_index))
            stack.append((worst_index, end))
    return [p for p, k in zip(points, keep) if k]


def split_stroke(points, max_points=jobs.MAX_POINTS_PER_STROKE):
    """Split into pieces of at most ``max_points``; neighbours share a point."""
    if len(points) <= max_points:
        return [list(points)]
    pieces = []
    start = 0
    while True:
        end = start + max_points
        pieces.append(list(points[start:end]))
        if end >= len(points):
            return pieces
        start = end - 1


def process_stroke(raw_points, canvas_px, extent_mm):
    """One raw pixel stroke -> one or more mm strokes (lists of [u, v])."""
    mm = [clamp_to_patch(px_to_mm(p, canvas_px, extent_mm), extent_mm) for p in raw_points]
    mm = drop_close_points(mm, JITTER_MM)
    mm = simplify_rdp(mm, SIMPLIFY_TOLERANCE_MM)
    mm = [round_point(p, extent_mm) for p in mm]
    mm = drop_close_points(mm, MIN_POINT_SPACING_MM, SPACING_MARGIN_MM)
    return [[list(p) for p in piece] for piece in split_stroke(mm)]


def process_drawing(raw_strokes, canvas_px, extent_mm):
    """All raw strokes -> ``Processed`` (strokes in mm, stats, drawn length)."""
    if not aspect_matches(canvas_px, extent_mm):
        w, h = canvas_px
        raise DrawingError(
            f"The canvas is {w} x {h} px, which doesn't match the patch's "
            f"{extent_mm[0]} x {extent_mm[1]} mm shape. Reload the page and draw again.",
            code="aspect_mismatch",
        )
    strokes = []
    for raw in raw_strokes:
        strokes.extend(process_stroke(raw, canvas_px, extent_mm))
    draw_length, _travel = jobs.raw_lengths(strokes)
    return Processed(strokes, jobs.compute_stats(strokes), draw_length)


def limit_errors(processed):
    """Messages for each job limit the processed drawing goes over."""
    errors = []
    stats = processed.stats
    if stats["stroke_count"] > jobs.MAX_STROKES:
        errors.append(
            f"Too many strokes after processing: {stats['stroke_count']}. The limit is {jobs.MAX_STROKES} "
            f"(long strokes count once per {jobs.MAX_POINTS_PER_STROKE} points)."
        )
    if stats["point_count"] > jobs.MAX_POINTS:
        errors.append(f"Too many points: {stats['point_count']}. The limit is {jobs.MAX_POINTS}.")
    if processed.draw_length_mm > jobs.MAX_DRAW_LENGTH_MM:
        errors.append(
            f"Too much drawing: {processed.draw_length_mm:.0f} mm of lines. "
            f"The limit is {jobs.MAX_DRAW_LENGTH_MM:.0f} mm."
        )
    return errors
