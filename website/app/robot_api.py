"""Robot API, ``/api/robot/v1`` (PLAN.md section 3), and the robot-token CLI.

Every request needs ``Authorization: Bearer <robot token>``. The server keeps
only the token's SHA-256: in the database (``flask robot create-token``) or in
``PINCHY_ROBOT_TOKEN_SHA256``, which takes precedence.
"""

import hashlib
import hmac
import json
import re
import secrets

import click
from flask import Blueprint, Response, current_app, jsonify, request
from flask.cli import AppGroup
from jsonschema import Draft202012Validator

from . import jobs, job_store
from .catalog import store_catalog
from .clock import iso, now
from .db import get_db, transaction

bp = Blueprint("robot_api", __name__, url_prefix="/api/robot/v1")

RFC3339 = r"^[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}(\.[0-9]{1,9})?(Z|[+-][0-9]{2}:[0-9]{2})$"
MAX_EVENTS_PER_BATCH = 200
MAX_DETAIL_CHARS = 300

# Bodies. Unknown keys are ignored so the bridge can add fields without
# breaking older servers; the fields below are checked strictly.
HEARTBEAT_SCHEMA = {
    "type": "object",
    "required": ["robot_id", "sent_at", "bridge_version", "accepts", "catalog_version", "session",
                 "contact_enabled", "active_job_id", "inbox_count"],
    "properties": {
        "robot_id": {"type": "string", "pattern": "^[A-Za-z0-9_-]{1,64}$"},
        "sent_at": {"type": "string", "pattern": RFC3339},
        "bridge_version": {"type": "string", "maxLength": 64},
        "accepts": {
            "type": "object",
            "required": ["drawing_job"],
            "properties": {
                "drawing_job": {"type": "array", "maxItems": 16, "items": {"type": "integer", "minimum": 1}},
            },
        },
        "catalog_version": {"type": ["string", "null"], "pattern": "^[A-Za-z0-9_.-]{1,64}$"},
        "session": {"enum": ["offline", "mock", "hardware"]},
        "contact_enabled": {"type": "boolean"},
        "active_job_id": {"type": ["string", "null"], "maxLength": 64},
        "inbox_count": {"type": "integer", "minimum": 0},
    },
}

ACK_SCHEMA = {
    "type": "object",
    "required": ["lease_id", "result"],
    "properties": {
        "lease_id": {"type": "string", "minLength": 1, "maxLength": 128},
        "result": {"enum": ["received", "rejected"]},
        "reason": {"type": ["string", "null"], "maxLength": MAX_DETAIL_CHARS},
    },
}

EVENTS_SCHEMA = {
    "type": "object",
    "required": ["events"],
    "properties": {
        "events": {
            "type": "array",
            "minItems": 1,
            "maxItems": MAX_EVENTS_PER_BATCH,
            "items": {
                "type": "object",
                "required": ["seq", "at", "state"],
                "properties": {
                    "seq": {"type": "integer", "minimum": 1},
                    "at": {"type": "string", "pattern": RFC3339},
                    "state": {"enum": list(jobs.ROBOT_EVENT_STATES)},
                    "detail": {"type": ["string", "null"], "maxLength": MAX_DETAIL_CHARS},
                    "part": {"type": ["integer", "null"], "minimum": 1},
                    "parts": {"type": ["integer", "null"], "minimum": 1},
                    "progress": {"type": ["number", "null"], "minimum": 0, "maximum": 1},
                },
            },
        },
    },
}

_validators = {}


def _body_errors(schema, body):
    validator = _validators.get(id(schema))
    if validator is None:
        validator = _validators[id(schema)] = Draft202012Validator(schema)
    errors = []
    for error in sorted(validator.iter_errors(body), key=lambda e: list(map(str, e.absolute_path))):
        path = "".join(f"[{p}]" if isinstance(p, int) else f".{p}" for p in error.absolute_path)
        errors.append(f"body{path}: {error.message}")
    return errors


def _error(status, error, message, **extra):
    response = jsonify({"error": error, "message": message, **extra})
    response.status_code = status
    return response


def _no_content():
    return Response(status=204)


def _json_body():
    body = request.get_json(silent=True)
    if body is None:
        return None, _error(400, "bad_request", "Send a JSON body with Content-Type: application/json.")
    return body, None


# --------------------------------------------------------------------------
# Token
# --------------------------------------------------------------------------


def hash_token(token):
    return hashlib.sha256(token.encode("utf-8")).hexdigest()


def expected_token_hash():
    configured = current_app.config.get("ROBOT_TOKEN_SHA256")
    if configured:
        return configured.strip().lower()
    row = get_db().execute("SELECT token_sha256 FROM robot WHERE id = 1").fetchone()
    return row["token_sha256"]


def create_token(conn, ts):
    """Make a new robot token, store its SHA-256, and return the token itself."""
    token = secrets.token_urlsafe(32)
    with transaction(conn):
        conn.execute("UPDATE robot SET token_sha256 = ?, token_created_at = ? WHERE id = 1", (hash_token(token), ts))
    return token


@bp.before_request
def require_robot_token():
    scheme, _, token = request.headers.get("Authorization", "").partition(" ")
    token = token.strip()
    expected = expected_token_hash()
    if scheme.lower() != "bearer" or not token or not expected or not hmac.compare_digest(hash_token(token),
                                                                                          expected):
        response = _error(401, "unauthorized", "A valid robot token is required.")
        response.headers["WWW-Authenticate"] = 'Bearer realm="pinchy-robot"'
        return response
    return None


# --------------------------------------------------------------------------
# Endpoints
# --------------------------------------------------------------------------


@bp.put("/catalog")
def put_catalog():
    body, error = _json_body()
    if error:
        return error
    conn = get_db()
    with transaction(conn):
        errors = store_catalog(conn, body, now())
    if errors:
        return _error(422, "invalid_catalog", "The surface catalog is not valid.", errors=errors)
    return _no_content()


@bp.post("/heartbeat")
def heartbeat():
    body, error = _json_body()
    if error:
        return error
    errors = _body_errors(HEARTBEAT_SCHEMA, body)
    if errors:
        return _error(422, "invalid_heartbeat", "The heartbeat is not valid.", errors=errors)
    known = {key: body[key] for key in HEARTBEAT_SCHEMA["properties"]}
    conn = get_db()
    ts = now()
    with transaction(conn):
        conn.execute("UPDATE robot SET last_heartbeat_at = ?, heartbeat_json = ? WHERE id = 1",
                     (ts, json.dumps(known)))
        cancel_ids = job_store.cancel_relay_ids(conn, ts, current_app.config["CANCEL_RELAY_HOURS"])
    return jsonify({"server_time": iso(ts, millis=True), "cancel_job_ids": cancel_ids})


@bp.get("/jobs/next")
def next_job():
    conn = get_db()
    row = conn.execute("SELECT heartbeat_json FROM robot WHERE id = 1").fetchone()
    heartbeat = json.loads(row["heartbeat_json"]) if row["heartbeat_json"] else None
    with transaction(conn):
        if heartbeat is None:
            # Without a heartbeat we don't know which versions or catalog it has.
            job_store.expire_leases(conn, now())
            lease = None
        else:
            lease = job_store.lease_next_job(
                conn, now(), current_app.config["LEASE_SECONDS"],
                heartbeat["accepts"].get("drawing_job", []), heartbeat.get("catalog_version"),
            )
    if lease is None:
        return _no_content()
    current_app.logger.info("job leased job_id=%s", lease["job"]["job_id"])
    # Serialize ourselves so the job's numbers go out exactly as stored.
    return Response(json.dumps(lease, ensure_ascii=False, separators=(",", ":")), status=200,
                    mimetype="application/json")


@bp.post("/jobs/<job_id>/ack")
def ack(job_id):
    body, error = _json_body()
    if error:
        return error
    errors = _body_errors(ACK_SCHEMA, body)
    if errors:
        return _error(422, "invalid_ack", "The ack is not valid.", errors=errors)
    conn = get_db()
    with transaction(conn):
        outcome, message = job_store.ack_job(conn, job_id, body["lease_id"], body["result"],
                                             _clean_text(body.get("reason")), now())
    if outcome == job_store.ACK_OK:
        current_app.logger.info("job acked job_id=%s result=%s", job_id, body["result"])
        return _no_content()
    if outcome == job_store.ACK_JOB_NOT_FOUND:
        return _error(404, "job_not_found", message)
    return _error(409, outcome, message)


@bp.post("/jobs/<job_id>/events")
def events(job_id):
    body, error = _json_body()
    if error:
        return error
    errors = _body_errors(EVENTS_SCHEMA, body)
    for index, event in enumerate(body.get("events", []) if isinstance(body, dict) else []):
        if isinstance(event, dict) and isinstance(event.get("part"), int) and isinstance(event.get("parts"), int) \
                and event["part"] > event["parts"]:
            errors.append(f"body.events[{index}]: part {event['part']} is more than parts {event['parts']}")
    if errors:
        return _error(422, "invalid_events", "The events are not valid.", errors=errors)
    conn = get_db()
    if job_store.get_job(conn, job_id) is None:
        return _error(404, "job_not_found", "No such job.")
    cleaned = [dict(event, detail=_clean_text(event.get("detail"))) for event in body["events"]]
    try:
        with transaction(conn):
            applied = job_store.apply_robot_events(conn, job_id, cleaned, now())
    except job_store.EventConflict as conflict:
        current_app.logger.warning("events refused job_id=%s seq=%s: %s", job_id, conflict.seq, conflict.message)
        return _error(409, conflict.error, conflict.message, job_state=conflict.job_state, seq=conflict.seq)
    if applied:
        current_app.logger.info("events stored job_id=%s count=%d", job_id, applied)
    return _no_content()


_CONTROL = re.compile(r"[\x00-\x08\x0b-\x1f\x7f]")


def _clean_text(text):
    """Drop control characters from robot-supplied text; '' and None become None."""
    if not text:
        return None
    return _CONTROL.sub("", text).strip() or None


# --------------------------------------------------------------------------
# CLI: flask --app app robot create-token
# --------------------------------------------------------------------------

robot_cli = AppGroup("robot", help="Robot credential commands.")


@robot_cli.command("create-token")
def create_token_command():
    """Create or replace the robot token. Prints it once; only its hash is kept."""
    token = create_token(get_db(), now())
    click.echo(token)
    click.echo("Saved its SHA-256. Put the token in ~/.config/pinchy/web_bridge.token on the Jetson "
               "(chmod 600). Any previous token no longer works.", err=True)
    if current_app.config.get("ROBOT_TOKEN_SHA256"):
        click.echo("Warning: PINCHY_ROBOT_TOKEN_SHA256 is set and takes precedence over this token.", err=True)
