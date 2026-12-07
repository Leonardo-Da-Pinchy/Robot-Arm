"""Configuration, read from environment variables.

Every setting has a safe default for local development. ``create_app`` takes an
optional mapping that overrides these (the tests use it).
"""

import os
from pathlib import Path

WEBSITE_DIR = Path(__file__).resolve().parents[1]
REPO_DIR = WEBSITE_DIR.parent
DEFAULT_SEED_CATALOG = REPO_DIR / "interfaces" / "drawing_job" / "examples" / "surface_catalog.example.json"


def _env_bool(name, default=False):
    value = os.environ.get(name)
    if value is None:
        return default
    return value.strip().lower() in {"1", "true", "yes", "on"}


def _env_int(name, default):
    value = os.environ.get(name)
    return default if value is None or value.strip() == "" else int(value)


def _env_float(name, default):
    value = os.environ.get(name)
    return default if value is None or value.strip() == "" else float(value)


def load_config():
    """Return the app settings from ``PINCHY_*`` environment variables."""
    return {
        # SQLite file. The folder is created if it doesn't exist.
        "DB_PATH": os.environ.get("PINCHY_DB_PATH", str(WEBSITE_DIR / "instance" / "pinchy.sqlite3")),
        # Load the example surface catalog when the database has none. Development only.
        "DEV_ASSUME_ONLINE": _env_bool("PINCHY_DEV_ASSUME_ONLINE"),
        "DEV_SEED_CATALOG": _env_bool("PINCHY_DEV_SEED_CATALOG", False),
        "DEV_SEED_CATALOG_PATH": os.environ.get("PINCHY_DEV_SEED_CATALOG_PATH", str(DEFAULT_SEED_CATALOG)),
        # Request limits (PLAN.md section 2).
        "MAX_CONTENT_LENGTH": _env_int("PINCHY_MAX_BODY_BYTES", 1024 * 1024),
        "SUBMIT_LIMIT_PER_HOUR": _env_int("PINCHY_SUBMIT_LIMIT_PER_HOUR", 10),
        "QUEUE_CAP": _env_int("PINCHY_QUEUE_CAP", 20),
        # Robot protocol timing (PLAN.md section 3).
        "LEASE_SECONDS": _env_float("PINCHY_LEASE_SECONDS", 60.0),
        "ROBOT_OFFLINE_AFTER_S": _env_float("PINCHY_ROBOT_OFFLINE_AFTER_S", 30.0),
        "CANCEL_RELAY_HOURS": _env_float("PINCHY_CANCEL_RELAY_HOURS", 24.0),
        # SHA-256 (hex) of the robot token. When set it is used instead of the
        # token stored by `flask robot create-token`. Handy for local tests.
        "ROBOT_TOKEN_SHA256": os.environ.get("PINCHY_ROBOT_TOKEN_SHA256", ""),
        # Number of reverse proxies in front of the app (e.g. 1 behind Caddy), so
        # the per-IP limit sees the visitor's address and not the proxy's.
        "TRUST_PROXY_HOPS": _env_int("PINCHY_TRUST_PROXY_HOPS", 0),
        "LOG_LEVEL": os.environ.get("PINCHY_LOG_LEVEL", "INFO"),
    }
