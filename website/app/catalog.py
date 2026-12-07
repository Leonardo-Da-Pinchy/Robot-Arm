"""Surface catalog storage, robot status, and the selection screen.

The robot uploads its ``surface_catalog`` v1 (``PUT /api/robot/v1/catalog``).
The selection screen offers only ``enabled`` patches and labels those that
aren't ``contact_qualified`` as *air drawing*.
"""

import json
from pathlib import Path

from flask import Blueprint, abort, current_app, render_template

from . import jobs
from .clock import iso, now
from .db import get_db, transaction
from .job_store import cancel_stale_catalog_jobs, count_waiting

bp = Blueprint("catalog", __name__)


# --------------------------------------------------------------------------
# Storage
# --------------------------------------------------------------------------


def get_catalog(conn=None):
    row = (conn or get_db()).execute("SELECT catalog_json FROM robot WHERE id = 1").fetchone()
    return json.loads(row["catalog_json"]) if row and row["catalog_json"] else None


def store_catalog(conn, catalog, ts):
    """Validate and store a catalog. Returns a list of errors (empty on success).

    A new ``catalog_version`` cancels queued jobs drawn for the old one (they
    could never be delivered). Re-uploading the same version with different
    contents is refused: the version must change whenever a patch changes.
    """
    errors = jobs.validate_catalog(catalog)
    if errors:
        return errors
    current = get_catalog(conn)
    if current is not None and current["catalog_version"] == catalog["catalog_version"]:
        if current != catalog:
            return [
                f"catalog.catalog_version: {catalog['catalog_version']!r} is already stored with different "
                "contents; change catalog_version whenever a patch changes"
            ]
        return []
    conn.execute(
        "UPDATE robot SET catalog_json = ?, catalog_version = ?, catalog_updated_at = ? WHERE id = 1",
        (jobs.canonical_json(catalog), catalog["catalog_version"], ts),
    )
    cancel_stale_catalog_jobs(conn, catalog["catalog_version"], ts)
    current_app.logger.info("catalog stored version=%s patches=%d", catalog["catalog_version"],
                            len(catalog["patches"]))
    return []


def seed_dev_catalog(app):
    """Load the example catalog if the database has none (``PINCHY_DEV_SEED_CATALOG=1``)."""
    path = Path(app.config["DEV_SEED_CATALOG_PATH"])
    with app.app_context():
        conn = get_db()
        if get_catalog(conn) is not None:
            return False
        catalog = json.loads(path.read_text(encoding="utf-8"))
        with transaction(conn):
            errors = store_catalog(conn, catalog, now())
        if errors:
            raise RuntimeError(f"Seed catalog {path} is invalid: {errors}")
        app.logger.warning("Seeded the surface catalog from %s (development only)", path)
        return True


def robot_status(conn=None):
    """Online/offline from the last heartbeat, plus what the heartbeat said."""
    conn = conn or get_db()
    row = conn.execute("SELECT last_heartbeat_at, heartbeat_json FROM robot WHERE id = 1").fetchone()
    last = row["last_heartbeat_at"]
    heartbeat = json.loads(row["heartbeat_json"]) if row["heartbeat_json"] else {}
    ts = now()
    online = last is not None and ts - last <= current_app.config["ROBOT_OFFLINE_AFTER_S"]
    return {
        "online": online or current_app.config["DEV_ASSUME_ONLINE"],
        "assumed_online": not online and current_app.config["DEV_ASSUME_ONLINE"],
        "ever_seen": last is not None,
        "last_seen_at": iso(last),
        "seconds_since_heartbeat": None if last is None else max(0, round(ts - last)),
        "session": heartbeat.get("session"),
        "contact_enabled": heartbeat.get("contact_enabled"),
        "catalog_version": heartbeat.get("catalog_version"),
    }


def public_status():
    """What the pages show about the robot, catalog and queue."""
    conn = get_db()
    catalog = get_catalog(conn)
    return {
        "robot": robot_status(conn),
        "catalog_version": catalog["catalog_version"] if catalog else None,
        "queue": {"waiting": count_waiting(conn), "cap": current_app.config["QUEUE_CAP"]},
    }


# --------------------------------------------------------------------------
# Selection screen
# --------------------------------------------------------------------------


def group_objects(catalog):
    """Objects in catalog order, each with its enabled patches."""
    objects = {}
    for patch in catalog["patches"] if catalog else []:
        entry = objects.setdefault(patch["object"], {"object": patch["object"], "name": patch["object_name"],
                                                     "patches": [], "disabled": []})
        (entry["patches"] if patch["enabled"] else entry["disabled"]).append(patch)
    return list(objects.values())


@bp.get("/")
def index():
    catalog = get_catalog()
    objects = group_objects(catalog)
    return render_template(
        "select_object.html",
        catalog=catalog,
        available=[o for o in objects if o["patches"]],
        unavailable=[o for o in objects if not o["patches"]],
        status=public_status(),
    )


@bp.get("/objects/<object_id>")
def object_faces(object_id):
    catalog = get_catalog()
    match = next((o for o in group_objects(catalog) if o["object"] == object_id), None)
    if match is None or not match["patches"]:
        abort(404, description="That object isn't available for drawing.")
    return render_template("select_face.html", obj=match, catalog=catalog, status=public_status())
