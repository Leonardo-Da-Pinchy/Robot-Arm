"""WSGI entry point: ``gunicorn wsgi:app`` from the ``website/`` folder."""

from app import create_app

app = create_app()
