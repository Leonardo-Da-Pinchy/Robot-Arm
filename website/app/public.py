"""Public pages and API: canvas, submit, status page, cancel link, health.

No logins. A submitted job gets a private status link,
``/jobs/<job_id>?key=<secret>``; the server keeps only a hash of the secret.
"""

import hashlib
import hmac
import json
import secrets

from flask import Blueprint, Response, abort, current_app, jsonify, render_template, request, url_for

from . import drawing, jobs, job_store
from .catalog import get_catalog, public_status
from .clock import iso, now
from .db import get_db, transaction
from .limits import LimitError, check_submit_allowed, record_submit

bp = Blueprint("public", __name__)


@bp.post("/api/drawing")
def preview_svg():
    """Echo the studio drawing as inert text, without creating a robot job."""
    if request.mimetype != "image/svg+xml":
        return Response("Send SVG source.", status=415, mimetype="text/plain")
    svg = request.get_data()
    if not svg.strip():
        return Response("The drawing is empty.", status=400, mimetype="text/plain")
    return Response(svg, mimetype="text/plain")


def _error(status, error, message, **extra):
    response = jsonify({"error": error, "message": message, **extra})
    response.status_code = status
    return response


def hash_key(key):
    return hashlib.sha256(key.encode("utf-8")).hexdigest()


def client_ip():
    return request.remote_addr or "unknown"


# --------------------------------------------------------------------------
# Canvas
# --------------------------------------------------------------------------


def _enabled_patch(catalog, patch_id):
    patch = jobs.find_patch(catalog, patch_id) if catalog else None
    return patch if patch is not None and patch["enabled"] else None


@bp.get("/api/drawing-rules")
def drawing_rules():
    return {
        "processing": {
            "simplify_tolerance_mm": drawing.SIMPLIFY_TOLERANCE_MM,
            "min_point_spacing_mm": drawing.MIN_POINT_SPACING_MM,
            "jitter_mm": drawing.JITTER_MM,
            "round_decimals": drawing.ROUND_DECIMALS,
        },
        "limits": {
            "strokes": jobs.MAX_STROKES,
            "points": jobs.MAX_POINTS,
            "points_per_stroke": jobs.MAX_POINTS_PER_STROKE,
            "draw_length_mm": jobs.MAX_DRAW_LENGTH_MM,
            "raw_points": drawing.MAX_RAW_POINTS,
            "raw_points_per_stroke": drawing.MAX_RAW_POINTS_PER_STROKE,
            "title_chars": drawing.MAX_TITLE_CHARS,
        },
    }


@bp.get("/draw/<patch_id>")
def draw(patch_id):
    catalog = get_catalog()
    patch = _enabled_patch(catalog, patch_id)
    if patch is None:
        abort(404, description="That surface isn't available for drawing. Pick another one.")
    canvas_px = drawing.canvas_size_for(patch["extent_mm"])
    config = {
        "catalog_version": catalog["catalog_version"],
        "patch_id": patch["patch_id"],
        "extent_mm": patch["extent_mm"],
        "canvas_px": canvas_px,
        "submit_url": url_for("public.submit_job"),
        **drawing_rules(),
    }
    if request.accept_mimetypes.best == "application/json":
        return jsonify(config)
    return render_template("draw.html", patch=patch, catalog=catalog, config=config, canvas_px=canvas_px,
                           status=public_status())


# --------------------------------------------------------------------------
# Submit
# --------------------------------------------------------------------------


@bp.post("/api/jobs")
def submit_job():
    payload = request.get_json(silent=True)
    if payload is None:
        return _error(400, "bad_request", "Send the drawing as JSON.")
    try:
        submission = drawing.parse_submission(payload)
    except drawing.DrawingError as exc:
        status = 400 if exc.code == "bad_request" else 422
        return _error(status, exc.code, exc.errors[0], errors=exc.errors)

    conn = get_db()
    catalog = get_catalog(conn)
    if catalog is None:
        return _error(503, "no_catalog", "The robot hasn't published its drawing surfaces yet.")
    if submission.catalog_version != catalog["catalog_version"]:
        return _error(409, "catalog_changed",
                      "The robot's surfaces changed since this page was opened. Reload the page and draw again.")
    patch = _enabled_patch(catalog, submission.patch_id)
    if patch is None:
        return _error(409, "patch_unavailable", "That surface isn't available for drawing any more.")

    ip = client_ip()
    try:
        with transaction(conn):  # cheap early refusal before processing
            check_submit_allowed(conn, ip, now())
    except LimitError as exc:
        return _limit_response(exc)

    try:
        processed = drawing.process_drawing(submission.strokes, submission.canvas_px, patch["extent_mm"])
    except drawing.DrawingError as exc:
        return _error(422, exc.code, exc.errors[0], errors=exc.errors)
    over = drawing.limit_errors(processed)
    if over:
        return _error(422, "over_budget", over[0], errors=over, stats=processed.stats)

    ts = now()
    job = jobs.build_job(
        job_id=jobs.new_job_id(ts),
        created_at=iso(ts),
        title=submission.title,
        patch=patch,
        catalog_version=catalog["catalog_version"],
        strokes=processed.strokes,
    )
    errors = jobs.validate_job(job, catalog)
    if errors:
        current_app.logger.error("built job failed validation: %s", errors)
        return _error(422, "invalid_job", errors[0], errors=errors)

    key = secrets.token_urlsafe(24)
    try:
        with transaction(conn):
            check_submit_allowed(conn, ip, ts)
            job_store.create_job(conn, job, hash_key(key), ts)
            record_submit(conn, ip, ts)
    except LimitError as exc:
        return _limit_response(exc)

    current_app.logger.info("job queued job_id=%s patch=%s points=%d", job["job_id"],
                            job["target"]["patch_id"], job["stats"]["point_count"])
    status_url = url_for("public.job_page", job_id=job["job_id"], key=key)
    response = jsonify({"job_id": job["job_id"], "status_url": status_url, "stats": job["stats"]})
    response.status_code = 201
    response.headers["Location"] = status_url
    return response


def _limit_response(exc):
    response = _error(exc.status, exc.error, exc.message)
    if exc.retry_after:
        response.headers["Retry-After"] = str(exc.retry_after)
    return response


# --------------------------------------------------------------------------
# Status and cancel
# --------------------------------------------------------------------------


def _job_for_key(job_id, key):
    """The job row if ``key`` is its secret; otherwise an error response."""
    conn = get_db()
    row = job_store.get_job(conn, job_id)
    if row is None:
        return None, _error(404, "job_not_found", "There's no job with that link.")
    if not key or not hmac.compare_digest(hash_key(key), row["cancel_key_hash"]):
        return None, _error(403, "wrong_key", "This link's key doesn't match the job.")
    return row, None


def _event_view(row):
    return {
        "at": row["at"],
        "source": row["source"],
        "state": row["state"],
        "label": job_store.STATE_LABELS.get(row["state"], row["state"]),
        "detail": row["detail"],
        "part": row["part"],
        "parts": row["parts"],
        "progress": row["progress"],
    }


def job_status(row):
    conn = get_db()
    job = json.loads(row["job_json"])
    catalog = get_catalog(conn)
    patch = jobs.find_patch(catalog, job["target"]["patch_id"]) if catalog else None
    started = row["started_at"] is not None
    return {
        "job_id": row["job_id"],
        "title": row["title"],
        "state": row["state"],
        "label": job_store.STATE_LABELS.get(row["state"], row["state"]),
        "terminal": row["state"] in jobs.TERMINAL_STATES,
        "cancellable": jobs.cancel_allowed(row["state"], started),
        "created_at": job["created_at"],
        "patch_id": job["target"]["patch_id"],
        "surface": f"{patch['object_name']}, {patch['face_name']}" if patch else job["target"]["patch_id"],
        "extent_mm": job["extent_mm"],
        "stats": job["stats"],
        "queue_position": job_store.queue_position(conn, row),
        "part": row["part"],
        "parts": row["parts"],
        "progress": row["progress"],
        "events": [_event_view(e) for e in job_store.job_events(conn, row["job_id"])],
    }


def _refresh_leases():
    """Return jobs with a lapsed lease to the queue, so status pages are current.
    Opens a write transaction only when there is something to expire."""
    conn = get_db()
    ts = now()
    if job_store.has_expired_leases(conn, ts):
        with transaction(conn):
            job_store.expire_leases(conn, ts)


@bp.get("/jobs/<job_id>")
def job_page(job_id):
    _refresh_leases()
    row, error = _job_for_key(job_id, request.args.get("key", ""))
    if error:
        abort(error.status_code, description=error.get_json()["message"])
    job = json.loads(row["job_json"])
    response = Response(render_template("job.html", info=job_status(row), job=job, status=public_status()))
    response.headers["Cache-Control"] = "no-store"
    response.headers["X-Robots-Tag"] = "noindex"
    return response


@bp.get("/api/jobs/<job_id>")
def job_status_api(job_id):
    _refresh_leases()
    key = request.headers.get("X-Job-Key") or request.args.get("key", "")
    row, error = _job_for_key(job_id, key)
    if error:
        return error
    response = jsonify(job_status(row))
    response.headers["Cache-Control"] = "no-store"
    return response


@bp.post("/api/jobs/<job_id>/move")
def move_job(job_id):
    body = request.get_json(silent=True)
    if not isinstance(body, dict) or not all(isinstance(body.get(k), str) for k in ("other", "other_key", "direction")):
        return _error(400, "bad_request", "Choose a waiting job to move.")
    conn = get_db()
    with transaction(conn):
        row, error = _job_for_key(job_id, request.headers.get("X-Job-Key", ""))
        if error:
            return error
        other, error = _job_for_key(body["other"], body["other_key"])
        if error:
            return error
        rank, target = row["queue_rank"], other["queue_rank"]
        direction = "up" if target < rank else "down"
        if rank == target or direction != body["direction"] or any(j["state"] != "queued" for j in (row, other)):
            return _error(409, "queue_changed", "The queue changed. Try again.")
        conn.execute("UPDATE jobs SET queue_rank = NULL WHERE job_id = ?", (job_id,))
        conn.execute("UPDATE jobs SET queue_rank = ? WHERE job_id = ?", (rank, other["job_id"]))
        conn.execute("UPDATE jobs SET queue_rank = ? WHERE job_id = ?", (target, job_id))
        return jsonify({"position": job_store.queue_position(conn, job_store.get_job(conn, job_id)),
                        "other_position": job_store.queue_position(conn, job_store.get_job(conn, other["job_id"]))})


@bp.post("/api/jobs/<job_id>/cancel")
def cancel(job_id):
    body = request.get_json(silent=True) or {}
    key = request.headers.get("X-Job-Key") or (body.get("key") if isinstance(body, dict) else "") or ""
    row, error = _job_for_key(job_id, key if isinstance(key, str) else "")
    if error:
        return error
    conn = get_db()
    with transaction(conn):
        ok, message = job_store.cancel_job(conn, job_id, now(), "Cancelled with the private link.")
    if not ok:
        return _error(409, "not_cancellable", message)
    current_app.logger.info("job cancelled job_id=%s", job_id)
    return jsonify(job_status(job_store.get_job(conn, job_id)))


# --------------------------------------------------------------------------
# Misc
# --------------------------------------------------------------------------


@bp.get("/api/status")
def status_api():
    return jsonify(public_status())


@bp.get("/healthz")
def healthz():
    try:
        get_db().execute("SELECT 1").fetchone()
    except Exception:  # noqa: BLE001 - any database failure means unhealthy
        return jsonify({"status": "error"}), 503
    return jsonify({"status": "ok"})

