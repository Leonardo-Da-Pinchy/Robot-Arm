"""Time helpers. The app reads the time through ``now()`` so tests can move it."""

import time
from datetime import datetime, timezone

from flask import current_app


def now():
    """Seconds since the epoch, from the app's clock (``config["CLOCK"]``)."""
    clock = current_app.config.get("CLOCK") or time.time
    return float(clock())


def iso(ts, millis=False):
    """RFC 3339 UTC timestamp ending in ``Z``, e.g. ``2026-12-06T21:04:11Z``."""
    if ts is None:
        return None
    moment = datetime.fromtimestamp(ts, tz=timezone.utc)
    if millis:
        return moment.strftime("%Y-%m-%dT%H:%M:%S.") + f"{moment.microsecond // 1000:03d}Z"
    return moment.strftime("%Y-%m-%dT%H:%M:%SZ")
