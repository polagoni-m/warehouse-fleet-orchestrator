"""FastAPI service: solve MAPF instances and run fleet simulations, with
results persisted through SQLAlchemy (SQLite by default, Postgres via URL)."""

from wfo.service.app import create_app

__all__ = ["create_app"]
