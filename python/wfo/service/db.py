"""Database models and session handling (SQLAlchemy 2.x).

The URL comes from ``WFO_DATABASE_URL`` (default ``sqlite:///./wfo.db``).
A Postgres URL such as ``postgresql+psycopg://user:pw@host/db`` works with
the same models; JSON columns map to JSON/JSONB-compatible types.
"""

from __future__ import annotations

import os
from datetime import UTC, datetime

from sqlalchemy import JSON, DateTime, Float, Integer, String, create_engine
from sqlalchemy.engine import Engine
from sqlalchemy.orm import DeclarativeBase, Mapped, mapped_column, sessionmaker

DEFAULT_URL = "sqlite:///./wfo.db"


class Base(DeclarativeBase):
    pass


def _now() -> datetime:
    return datetime.now(UTC)


class SolveRecord(Base):
    """One MAPF solve request and its result."""

    __tablename__ = "solves"

    id: Mapped[int] = mapped_column(Integer, primary_key=True)
    created_at: Mapped[datetime] = mapped_column(DateTime(timezone=True), default=_now)
    algorithm: Mapped[str] = mapped_column(String(16))
    agents: Mapped[int] = mapped_column(Integer)
    status: Mapped[str] = mapped_column(String(16))
    soc: Mapped[int] = mapped_column(Integer)
    makespan: Mapped[int] = mapped_column(Integer)
    runtime_ms: Mapped[float] = mapped_column(Float)
    request: Mapped[dict] = mapped_column(JSON)
    paths: Mapped[list] = mapped_column(JSON)


class SimRun(Base):
    """One lifelong simulation run and its summary metrics."""

    __tablename__ = "sim_runs"

    id: Mapped[int] = mapped_column(Integer, primary_key=True)
    created_at: Mapped[datetime] = mapped_column(DateTime(timezone=True), default=_now)
    robots: Mapped[int] = mapped_column(Integer)
    steps: Mapped[int] = mapped_column(Integer)
    allocator: Mapped[str] = mapped_column(String(16))
    completed: Mapped[int] = mapped_column(Integer)
    throughput: Mapped[float] = mapped_column(Float)
    violations: Mapped[int] = mapped_column(Integer)
    config: Mapped[dict] = mapped_column(JSON)
    metrics: Mapped[dict] = mapped_column(JSON)
    timeline: Mapped[list] = mapped_column(JSON)


def make_engine(url: str | None = None) -> Engine:
    url = url or os.environ.get("WFO_DATABASE_URL", DEFAULT_URL)
    kwargs = {}
    if url.startswith("sqlite"):
        kwargs["connect_args"] = {"check_same_thread": False}
    engine = create_engine(url, **kwargs)
    Base.metadata.create_all(engine)
    return engine


def make_sessionmaker(engine: Engine) -> sessionmaker:
    return sessionmaker(bind=engine, expire_on_commit=False)
