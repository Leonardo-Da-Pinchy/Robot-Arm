"""Leonardo Da Pinchy web server: draw on a surface patch, queue it for the robot.

``create_app(config)`` builds the Flask app. Settings come from ``PINCHY_*``
environment variables (see ``app/config.py``); ``config`` overrides them.
"""

import json
import logging

from flask import Flask, jsonify, render_template, request
from flask.json.provider import DefaultJSONProvider
from werkzeug.exceptions import HTTPException
from werkzeug.middleware.proxy_fix import ProxyFix

from . import catalog, db, previews, public, robot_api
from .config import WEBSITE_DIR, load_config

CONTENT_SECURITY_POLICY = (
    "default-src 'self'; img-src 'self' data: blob:; style-src 'self'; script-src 'self'; "
    "object-src 'none'; base-uri 'none'; form-action 'self'; frame-ancestors 'none'"
)

ERROR_MESSAGES = {
    400: "The request couldn't be understood.",
    404: "That page doesn't exist.",
    405: "That method isn't allowed here.",
}


def _reject_constant(name):
    raise ValueError(f"{name} is not valid JSON")


class StrictJSONProvider(DefaultJSONProvider):
    """Request bodies are RFC 8259 JSON: NaN and Infinity are a bad request, as on the Jetson."""

    def loads(self, s, **kwargs):
        return json.loads(s, parse_constant=_reject_constant, **kwargs)


def create_app(config=None):
    app = Flask(
        __name__,
        template_folder=str(WEBSITE_DIR / "templates"),
        static_folder=str(WEBSITE_DIR / "static"),
    )
    app.json = StrictJSONProvider(app)
    app.config.update(load_config())
    if config:
        app.config.update(config)

    logging.basicConfig(level=app.config["LOG_LEVEL"], format="%(asctime)s %(levelname)s %(name)s %(message)s")
    app.logger.setLevel(app.config["LOG_LEVEL"])

    if app.config["TRUST_PROXY_HOPS"]:
        hops = app.config["TRUST_PROXY_HOPS"]
        app.wsgi_app = ProxyFix(app.wsgi_app, x_for=hops, x_proto=hops, x_host=hops)

    db.init_app(app)
    previews.register(app)
    app.register_blueprint(catalog.bp)
    app.register_blueprint(public.bp)
    app.register_blueprint(robot_api.bp)
    app.cli.add_command(robot_api.robot_cli)

    if app.config["DEV_SEED_CATALOG"]:
        catalog.seed_dev_catalog(app)

    @app.after_request
    def security_headers(response):
        response.headers.setdefault("X-Content-Type-Options", "nosniff")
        response.headers.setdefault("Referrer-Policy", "no-referrer")
        response.headers.setdefault("X-Frame-Options", "DENY")
        response.headers.setdefault("Content-Security-Policy", CONTENT_SECURITY_POLICY)
        return response

    @app.errorhandler(HTTPException)
    def http_error(error):
        if error.description and error.description != type(error).description:
            message = error.description  # our own abort(..., description=...)
        elif error.code == 413:
            message = f"The request is larger than the {app.config['MAX_CONTENT_LENGTH'] / 2**20:g} MB limit."
        else:
            message = ERROR_MESSAGES.get(error.code, error.description or error.name)
        if request.path.startswith("/api/") or request.path == "/healthz":
            response = jsonify({"error": error.name.lower().replace(" ", "_"), "message": message})
            response.status_code = error.code
            return response
        return render_template("message.html", title=error.name, message=message), error.code

    return app
