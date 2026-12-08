"""Create or replace the robot token: ``python -m app.tools.robot_token``.

Same as ``flask --app app robot create-token``. Uses ``DATABASE_URL`` or
``PINCHY_DB_PATH`` like the server. Prints the new token once on stdout; the
database keeps only its SHA-256. Run it from the ``website/`` folder.
"""

import sys

from app import create_app
from app.clock import now
from app.db import get_db
from app.robot_api import create_token


def main():
    app = create_app()
    with app.app_context():
        token = create_token(get_db(), now())
        if app.config.get("ROBOT_TOKEN_SHA256"):
            print("Warning: PINCHY_ROBOT_TOKEN_SHA256 is set and takes precedence over this token.",
                  file=sys.stderr)
        print("Robot token saved (SHA-256 only) in " + ("the Postgres database" if app.config["DATABASE_URL"] else app.config["DB_PATH"]), file=sys.stderr)
    print(token)


if __name__ == "__main__":
    main()
