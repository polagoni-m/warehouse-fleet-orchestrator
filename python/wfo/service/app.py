"""HTTP API.

    GET  /health
    GET  /warehouse              layout of the default warehouse
    POST /solve                  one-shot MAPF (cbs | pp | pibt | lacam)
    GET  /solves/{id}
    POST /runs                   lifelong simulation (bounded size)
    GET  /runs, GET /runs/{id}

Run with ``uvicorn wfo.service.app:app`` (PYTHONPATH=python).
"""

from __future__ import annotations

from dataclasses import asdict
from typing import Annotated, Literal

from fastapi import Depends, FastAPI, HTTPException, Request
from pydantic import BaseModel, Field, model_validator
from sqlalchemy import select
from sqlalchemy.orm import Session

from wfo import __version__, core
from wfo.layout import make_warehouse
from wfo.service.db import SimRun, SolveRecord, make_engine, make_sessionmaker
from wfo.sim import SimConfig, Simulation

MAX_SIM_WORK = 400_000  # robots * steps per request
MAX_GRID_SIDE = 256  # rows and columns of a user-supplied map
MAX_AGENTS = 500  # agents per /solve request
MAX_SEED = 2**63 - 1  # seeds are passed to the C++ core as uint64


class SolveRequest(BaseModel):
    algorithm: Literal["cbs", "pp", "pibt", "lacam"] = "lacam"
    grid: list[str] | None = Field(
        default=None, description="Rows of the map ('#' = obstacle). Default: generated warehouse."
    )
    starts: list[tuple[int, int]] = Field(max_length=MAX_AGENTS, description="(x, y) per agent")
    goals: list[tuple[int, int]] = Field(max_length=MAX_AGENTS)
    time_limit_s: float = Field(default=5.0, gt=0, le=60)
    seed: int = Field(default=0, ge=0, le=MAX_SEED)

    @model_validator(mode="after")
    def _same_length(self) -> SolveRequest:
        if len(self.starts) != len(self.goals):
            raise ValueError("starts and goals must have the same length")
        if not self.starts:
            raise ValueError("at least one agent is required")
        if self.grid is not None and (
            len(self.grid) > MAX_GRID_SIDE or any(len(row) > MAX_GRID_SIDE for row in self.grid)
        ):
            raise ValueError(f"grid must be at most {MAX_GRID_SIDE} x {MAX_GRID_SIDE} cells")
        return self


class SolveResponse(BaseModel):
    id: int
    algorithm: str
    status: str
    success: bool
    soc: int
    makespan: int
    runtime_ms: float
    paths: list[list[tuple[int, int]]]
    conflicts: int


class RunRequest(BaseModel):
    robots: int = Field(default=30, ge=1, le=300)
    steps: int = Field(default=500, ge=1, le=5000)
    seed: int = Field(default=0, ge=0, le=MAX_SEED)
    allocator: Literal["hungarian", "ortools", "greedy"] = "hungarian"
    arrival_rate: float = Field(default=0.0, ge=0, le=10)
    backlog: int = Field(default=0, ge=0, le=1000)
    service_time: int = Field(default=2, ge=0, le=50)
    battery: bool = False
    stall_prob: float = Field(default=0.0, ge=0, le=0.2)
    block_prob: float = Field(default=0.0, ge=0, le=1)

    @model_validator(mode="after")
    def _bounded(self) -> RunRequest:
        if self.robots * self.steps > MAX_SIM_WORK:
            raise ValueError(f"robots * steps must be <= {MAX_SIM_WORK}")
        if self.arrival_rate == 0 and self.backlog == 0:
            self.backlog = 2 * self.robots
        return self


class RunSummary(BaseModel):
    id: int
    robots: int
    steps: int
    allocator: str
    completed: int
    throughput: float
    violations: int
    metrics: dict
    config: dict
    timeline: list[dict] | None = None


def get_session(request: Request):
    with request.app.state.sessionmaker() as s:
        yield s


SessionDep = Annotated[Session, Depends(get_session)]


def _run_summary(r: SimRun, with_timeline: bool) -> RunSummary:
    return RunSummary(
        id=r.id,
        robots=r.robots,
        steps=r.steps,
        allocator=r.allocator,
        completed=r.completed,
        throughput=r.throughput,
        violations=r.violations,
        metrics=r.metrics,
        config=r.config,
        timeline=r.timeline if with_timeline else None,
    )


def create_app(database_url: str | None = None) -> FastAPI:
    app = FastAPI(title="warehouse-fleet-orchestrator", version=__version__)
    engine = make_engine(database_url)
    app.state.sessionmaker = make_sessionmaker(engine)

    @app.get("/health")
    def health() -> dict:
        return {"status": "ok", "version": __version__, "database": engine.url.get_backend_name()}

    @app.get("/warehouse")
    def warehouse() -> dict:
        wh = make_warehouse()
        g = wh.grid
        return {
            "width": g.width,
            "height": g.height,
            "rows": wh.render(),
            "pick_points": len(wh.pick_points),
            "pack_stations": [g.xy(v) for v in wh.pack_stations],
            "chargers": [g.xy(v) for v in wh.chargers],
        }

    @app.post("/solve", response_model=SolveResponse)
    def solve(req: SolveRequest, session: SessionDep) -> SolveResponse:
        try:
            grid = core.Grid.from_strings(req.grid) if req.grid else make_warehouse().grid
        except ValueError as e:
            raise HTTPException(status_code=422, detail=str(e)) from e

        def cell(xy: tuple[int, int]) -> int:
            x, y = xy
            if not (0 <= x < grid.width and 0 <= y < grid.height):
                raise HTTPException(status_code=422, detail=f"cell {xy} out of bounds")
            v = grid.id(x, y)
            if not grid.is_free(v):
                raise HTTPException(status_code=422, detail=f"cell {xy} is an obstacle")
            return v

        starts = [cell(s) for s in req.starts]
        goals = [cell(g) for g in req.goals]
        if len(set(starts)) != len(starts) or len(set(goals)) != len(goals):
            raise HTTPException(status_code=422, detail="starts and goals must be distinct cells")
        if req.algorithm == "cbs":
            r = core.cbs(grid, starts, goals, req.time_limit_s)
        elif req.algorithm == "pp":
            r = core.prioritized(grid, starts, goals, req.time_limit_s, req.seed)
        elif req.algorithm == "lacam":
            r = core.lacam(grid, starts, goals, req.time_limit_s, req.seed)
        else:
            r = core.pibt_solve(grid, starts, goals, 5000, req.seed)
        paths = [[tuple(grid.xy(v)) for v in p] for p in r.paths] if r.success else []
        conflicts = len(core.find_conflicts(grid, r.paths)) if r.success else 0
        rec = SolveRecord(
            algorithm=req.algorithm,
            agents=len(starts),
            status=r.status,
            soc=int(r.soc),
            makespan=int(r.makespan),
            runtime_ms=float(r.runtime_ms),
            request=req.model_dump(),
            paths=paths,
        )
        session.add(rec)
        session.commit()
        return SolveResponse(
            id=rec.id,
            algorithm=req.algorithm,
            status=r.status,
            success=r.success,
            soc=int(r.soc),
            makespan=int(r.makespan),
            runtime_ms=float(r.runtime_ms),
            paths=paths,
            conflicts=conflicts,
        )

    @app.get("/solves/{solve_id}")
    def get_solve(solve_id: int, session: SessionDep) -> dict:
        rec = session.get(SolveRecord, solve_id)
        if rec is None:
            raise HTTPException(status_code=404, detail="solve not found")
        return {
            "id": rec.id,
            "algorithm": rec.algorithm,
            "agents": rec.agents,
            "status": rec.status,
            "soc": rec.soc,
            "makespan": rec.makespan,
            "runtime_ms": rec.runtime_ms,
            "paths": rec.paths,
        }

    @app.post("/runs", response_model=RunSummary)
    def create_run(req: RunRequest, session: SessionDep) -> RunSummary:
        cfg = SimConfig(**req.model_dump())
        res = Simulation(cfg).run()
        metrics = {k: v for k, v in asdict(res).items() if k not in ("config", "timeline", "completed", "throughput")}
        rec = SimRun(
            robots=cfg.robots,
            steps=cfg.steps,
            allocator=cfg.allocator,
            completed=res.completed,
            throughput=res.throughput,
            violations=res.violations,
            config=req.model_dump(),
            metrics=metrics,
            timeline=res.timeline,
        )
        session.add(rec)
        session.commit()
        return _run_summary(rec, with_timeline=True)

    @app.get("/runs", response_model=list[RunSummary])
    def list_runs(session: SessionDep, limit: int = 20) -> list[RunSummary]:
        rows = session.scalars(select(SimRun).order_by(SimRun.id.desc()).limit(max(1, min(limit, 200)))).all()
        return [_run_summary(r, with_timeline=False) for r in rows]

    @app.get("/runs/{run_id}", response_model=RunSummary)
    def get_run(run_id: int, session: SessionDep) -> RunSummary:
        rec = session.get(SimRun, run_id)
        if rec is None:
            raise HTTPException(status_code=404, detail="run not found")
        return _run_summary(rec, with_timeline=True)

    return app


def __getattr__(name: str):
    # `uvicorn wfo.service.app:app` creates the default app lazily, so that
    # importing this module (e.g. in tests) does not touch the default DB.
    if name == "app":
        return create_app()
    raise AttributeError(name)
