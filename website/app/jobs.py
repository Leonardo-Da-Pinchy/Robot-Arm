"""drawing_job v1: builder, validator, content hash, and the job state machine.

The format is defined in ``interfaces/drawing_job/README.md``. The schemas in
``app/schemas/`` are byte-identical copies of the ones in ``interfaces/``
(a test checks this), so the website can be deployed on its own.

Everything here is pure: no database, no Flask.
"""

import hashlib
import json
import math
import secrets
from datetime import datetime, timezone
from functools import lru_cache
from pathlib import Path

from jsonschema import Draft202012Validator

SCHEMA_DIR = Path(__file__).resolve().parent / "schemas"

FORMAT = "pinchy.drawing_job"
VERSION = 1
CATALOG_FORMAT = "pinchy.surface_catalog"
TOOL = "standard_sharpie"

# Limits from the format README ("Checks beyond the schema").
MAX_STROKES = 200
MAX_POINTS_PER_STROKE = 80
MAX_POINTS = 2000
MAX_DRAW_LENGTH_MM = 3000.0
MAX_JOB_BYTES = 256 * 1024
MIN_POINT_SPACING_MM = 0.2
MAX_DECIMALS = 3
STATS_TOLERANCE_MM = 0.1
# Float slack for comparisons the README states exactly (bounds, spacing, stats).
EPSILON = 1e-9


# --------------------------------------------------------------------------
# Schemas
# --------------------------------------------------------------------------


@lru_cache(maxsize=None)
def _validator(name):
    schema = json.loads((SCHEMA_DIR / name).read_text(encoding="utf-8"))
    Draft202012Validator.check_schema(schema)
    return Draft202012Validator(schema)


def job_validator():
    return _validator("drawing_job.v1.schema.json")


def catalog_validator():
    return _validator("surface_catalog.v1.schema.json")


def _json_path(root, parts):
    out = root
    for part in parts:
        out += f"[{part}]" if isinstance(part, int) else f".{part}"
    return out


def _schema_message(error):
    """jsonschema's message, without dumping long arrays."""
    if error.validator in ("maxItems", "minItems") and isinstance(error.instance, list):
        bound = "at most" if error.validator == "maxItems" else "at least"
        return f"has {len(error.instance)} items; {bound} {error.validator_value} allowed"
    message = error.message
    return message if len(message) <= 200 else message[:197] + "..."


def _schema_errors(validator, document, root):
    errors = sorted(validator.iter_errors(document), key=lambda e: list(map(str, e.absolute_path)))
    return [f"{_json_path(root, e.absolute_path)}: {_schema_message(e)}" for e in errors]


# --------------------------------------------------------------------------
# Canonical JSON and hash
# --------------------------------------------------------------------------


def canonical_json(document):
    """UTF-8 text, keys sorted, no whitespace, numbers as Python serializes them."""
    return json.dumps(document, sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False)


def content_sha256(job):
    """SHA-256 of the canonical JSON of ``job`` without ``content_sha256``."""
    body = {key: value for key, value in job.items() if key != "content_sha256"}
    return hashlib.sha256(canonical_json(body).encode("utf-8")).hexdigest()


# --------------------------------------------------------------------------
# Stats
# --------------------------------------------------------------------------


def stroke_length(stroke):
    return sum(math.dist(a, b) for a, b in zip(stroke, stroke[1:]))


def raw_lengths(strokes):
    """(drawn length, pen-up travel in the order given), unrounded, in mm."""
    draw = sum(stroke_length(stroke) for stroke in strokes)
    travel = sum(math.dist(strokes[i][-1], strokes[i + 1][0]) for i in range(len(strokes) - 1))
    return draw, travel


def compute_stats(strokes):
    """The ``stats`` block. Lengths are rounded to 0.1 mm, like the example job."""
    draw, travel = raw_lengths(strokes)
    return {
        "stroke_count": len(strokes),
        "point_count": sum(len(stroke) for stroke in strokes),
        "draw_length_mm": round(draw, 1) + 0.0,
        "travel_length_mm": round(travel, 1) + 0.0,
    }


# --------------------------------------------------------------------------
# Builder
# --------------------------------------------------------------------------


def new_job_id(now_ts):
    """``dj_YYYYMMDD_`` plus 12 random hex digits."""
    day = datetime.fromtimestamp(now_ts, tz=timezone.utc).strftime("%Y%m%d")
    return f"dj_{day}_{secrets.token_hex(6)}"


def build_job(*, job_id, created_at, title, patch, catalog_version, strokes, canvas_px,
              simplify_tolerance_mm, min_point_spacing_mm):
    """Assemble a drawing_job v1 with stats and ``content_sha256``.

    ``patch`` is the catalog entry the drawing is for. The result still has to
    pass ``validate_job``.
    """
    job = {
        "format": FORMAT,
        "version": VERSION,
        "job_id": job_id,
        "created_at": created_at,
        "title": title,
        "target": {
            "catalog_version": catalog_version,
            "patch_id": patch["patch_id"],
            "object": patch["object"],
            "face": patch["face"],
        },
        "tool": TOOL,
        "frame": "patch_uv",
        "units": "mm",
        "extent_mm": list(patch["extent_mm"]),
        "strokes": strokes,
        "stats": compute_stats(strokes),
        "processing": {
            "canvas_px": list(canvas_px),
            "simplify_tolerance_mm": simplify_tolerance_mm,
            "min_point_spacing_mm": min_point_spacing_mm,
        },
    }
    job["content_sha256"] = content_sha256(job)
    return job


# --------------------------------------------------------------------------
# Validator
# --------------------------------------------------------------------------


def _numbers(value, path):
    if isinstance(value, bool):
        return
    if isinstance(value, (int, float)):
        yield path, value
    elif isinstance(value, dict):
        for key, item in value.items():
            yield from _numbers(item, f"{path}.{key}")
    elif isinstance(value, list):
        for index, item in enumerate(value):
            yield from _numbers(item, f"{path}[{index}]")


def _has_at_most_decimals(number, decimals):
    if isinstance(number, int):
        return True
    return math.isfinite(number) and round(number, decimals) == number


def find_patch(catalog, patch_id):
    for patch in catalog.get("patches", []):
        if patch.get("patch_id") == patch_id:
            return patch
    return None


def validate_job(job, catalog=None):
    """Return a list of reasons ``job`` is invalid (empty when it is valid).

    Runs the shared JSON Schema, then the README's checks beyond the schema.
    Check 7 (catalog match) runs only when ``catalog`` is given.
    """
    if not isinstance(job, dict):
        return ["job: must be a JSON object"]

    errors = []
    try:
        size = len(canonical_json(job).encode("utf-8"))
    except (TypeError, ValueError) as exc:
        return [f"job: cannot be serialized as JSON ({exc})"]
    # 5. Size.
    if size > MAX_JOB_BYTES:
        errors.append(f"job: serialized size is {size} bytes; the limit is {MAX_JOB_BYTES} (256 KiB)")

    schema_errors = _schema_errors(job_validator(), job, "job")
    if schema_errors:
        # The checks below assume the schema's structure.
        return errors + schema_errors

    width, height = job["extent_mm"]
    half_w, half_h = width / 2, height / 2
    strokes = job["strokes"]

    # 1. Every point inside the patch.
    for si, stroke in enumerate(strokes):
        for pi, (u, v) in enumerate(stroke):
            if abs(u) > half_w + EPSILON or abs(v) > half_h + EPSILON:
                errors.append(
                    f"job.strokes[{si}][{pi}]: point [{u}, {v}] is outside the patch "
                    f"(|u| <= {half_w}, |v| <= {half_h})"
                )

    # 2. At most 3 decimal places.
    for path, number in _numbers(job, "job"):
        if not _has_at_most_decimals(number, MAX_DECIMALS):
            errors.append(f"{path}: {number!r} has more than {MAX_DECIMALS} decimal places")

    # 3. Consecutive points at least 0.2 mm apart.
    for si, stroke in enumerate(strokes):
        for pi in range(1, len(stroke)):
            gap = math.dist(stroke[pi - 1], stroke[pi])
            if gap < MIN_POINT_SPACING_MM - EPSILON:
                errors.append(
                    f"job.strokes[{si}][{pi}]: only {gap:.3f} mm from the previous point; "
                    f"the minimum is {MIN_POINT_SPACING_MM} mm (a dot is a 1-point stroke)"
                )

    # 4. Total drawn length.
    draw, travel = raw_lengths(strokes)
    if draw > MAX_DRAW_LENGTH_MM + EPSILON:
        errors.append(f"job.strokes: drawn length is {draw:.1f} mm; the limit is {MAX_DRAW_LENGTH_MM:.0f} mm")

    # 6. Stats and hash.
    stats = job["stats"]
    if stats["stroke_count"] != len(strokes):
        errors.append(f"job.stats.stroke_count: says {stats['stroke_count']}, the job has {len(strokes)} strokes")
    point_count = sum(len(stroke) for stroke in strokes)
    if stats["point_count"] != point_count:
        errors.append(f"job.stats.point_count: says {stats['point_count']}, the job has {point_count} points")
    if abs(stats["draw_length_mm"] - draw) > STATS_TOLERANCE_MM + EPSILON:
        errors.append(f"job.stats.draw_length_mm: says {stats['draw_length_mm']}, the strokes give {draw:.3f}")
    if abs(stats["travel_length_mm"] - travel) > STATS_TOLERANCE_MM + EPSILON:
        errors.append(f"job.stats.travel_length_mm: says {stats['travel_length_mm']}, the strokes give {travel:.3f}")
    expected_hash = content_sha256(job)
    if job["content_sha256"] != expected_hash:
        errors.append(f"job.content_sha256: does not match the content (expected {expected_hash})")

    # target.object and target.face repeat the patch id.
    target = job["target"]
    if target["patch_id"] != f"{target['object']}.{target['face']}":
        errors.append(
            f"job.target: patch_id {target['patch_id']!r} does not match object {target['object']!r} "
            f"and face {target['face']!r}"
        )

    # 7. Catalog match.
    if catalog is not None:
        errors.extend(_catalog_match_errors(job, catalog))

    return errors


def _catalog_match_errors(job, catalog):
    target = job["target"]
    if target["catalog_version"] != catalog.get("catalog_version"):
        return [
            f"job.target.catalog_version: {target['catalog_version']!r} is not the current catalog "
            f"({catalog.get('catalog_version')!r})"
        ]
    patch = find_patch(catalog, target["patch_id"])
    if patch is None:
        return [f"job.target.patch_id: {target['patch_id']!r} is not in the catalog"]
    errors = []
    if not patch["enabled"]:
        errors.append(f"job.target.patch_id: {target['patch_id']!r} is not enabled")
    if patch["object"] != target["object"] or patch["face"] != target["face"]:
        errors.append("job.target: object and face do not match the catalog's patch")
    if list(patch["extent_mm"]) != list(job["extent_mm"]):
        errors.append(f"job.extent_mm: {job['extent_mm']} does not match the catalog's {patch['extent_mm']}")
    return errors


def validate_catalog(catalog):
    """Return a list of reasons a surface catalog is invalid (empty when valid)."""
    if not isinstance(catalog, dict):
        return ["catalog: must be a JSON object"]
    errors = _schema_errors(catalog_validator(), catalog, "catalog")
    if errors:
        return errors
    seen = set()
    for index, patch in enumerate(catalog["patches"]):
        patch_id = patch["patch_id"]
        if patch_id in seen:
            errors.append(f"catalog.patches[{index}].patch_id: {patch_id!r} appears more than once")
        seen.add(patch_id)
        if patch_id != f"{patch['object']}.{patch['face']}":
            errors.append(
                f"catalog.patches[{index}].patch_id: {patch_id!r} must be object.face "
                f"({patch['object']}.{patch['face']})"
            )
    return errors


# --------------------------------------------------------------------------
# Job states (PLAN.md section 3, "Job states")
# --------------------------------------------------------------------------

SERVER_STATES = ("queued", "delivered", "cancelled")
ROBOT_STATES = (
    "received", "rejected", "converted", "awaiting_operator", "skipped",
    "planning", "plan_failed", "executing", "stopped", "completed", "failed",
)
ALL_STATES = SERVER_STATES + ROBOT_STATES
# States the robot may send in an event. ``cancelled`` confirms a cancel the
# server relayed in a heartbeat (or cancels from awaiting_operator).
ROBOT_EVENT_STATES = ROBOT_STATES + ("cancelled",)
TERMINAL_STATES = frozenset({"cancelled", "skipped", "rejected", "failed", "completed"})
# Waiting for the robot or the operator, before any planning: these count
# toward the queue cap.
WAITING_STATES = ("queued", "delivered", "received", "converted", "awaiting_operator")
# A robot event in one of these shows the operator has started the job.
WORK_STARTED_STATES = frozenset({"planning", "executing", "plan_failed", "stopped", "completed", "failed"})

# Changes the robot may report, straight from the state diagram.
ROBOT_TRANSITIONS = {
    "delivered": {"received", "rejected"},
    "received": {"rejected", "converted"},
    "converted": {"awaiting_operator"},
    "awaiting_operator": {"skipped", "planning", "cancelled"},
    "planning": {"plan_failed", "executing"},
    "plan_failed": {"awaiting_operator", "failed"},
    "executing": {"awaiting_operator", "completed", "stopped"},
    "stopped": {"awaiting_operator", "failed"},
}

# What a robot event does to a job (see ``robot_event_effect``).
APPLY = "apply"            # the job moves to the event's state
NOTE = "note"              # recorded in the timeline; the state stays
LATE_CANCEL = "late_cancel"  # cancel lost the race: the job moves on from cancelled
REFUSE = "refuse"          # 409


def robot_event_effect(current, new, cancel_relay_open):
    """Decide what a robot event with state ``new`` does to a job in ``current``.

    - The diagram's transitions apply.
    - Repeating a non-terminal state (``executing`` with new ``progress``) applies.
    - On a job cancelled by its link:
      - ``cancelled`` is the robot's confirmation: noted;
      - while the cancel is still being relayed, a state showing the operator
        already started the job means the cancel came too late: the job
        follows the robot (``LATE_CANCEL``);
      - while relayed, ``skipped`` or ``rejected`` (the robot dropped it
        anyway) are noted;
      - anything else is refused.
    """
    if new not in ROBOT_EVENT_STATES:
        return REFUSE
    if current == "cancelled":
        if new == "cancelled":
            return NOTE
        if cancel_relay_open and new in WORK_STARTED_STATES:
            return LATE_CANCEL
        if cancel_relay_open and new in {"skipped", "rejected"}:
            return NOTE
        return REFUSE
    if new == current:
        return APPLY if current in ROBOT_STATES and current not in TERMINAL_STATES else REFUSE
    return APPLY if new in ROBOT_TRANSITIONS.get(current, set()) else REFUSE


def cancel_allowed(state, started):
    """The cancel link works while queued, or waiting for the operator before
    any part has been planned."""
    return state == "queued" or (state == "awaiting_operator" and not started)
