"""Lifelong warehouse simulation (grid world, discrete time).

Robots fetch items from pick points next to the shelves and bring them to
pack stations on the left wall. Every tick: inject faults -> scheduler picks
goals -> PIBT plans one conflict-free step -> monitor validates the step ->
robots move. Everything is seeded, so a run is reproducible.
"""

from __future__ import annotations

import random
import time
from dataclasses import asdict, dataclass, field

from wfo import core
from wfo.allocation import Task
from wfo.layout import DistanceOracle, LayoutSpec, make_warehouse
from wfo.monitor import ExecutionMonitor, FaultModel
from wfo.scheduler import Robot, RobotState, Scheduler, SchedulerConfig


@dataclass
class SimConfig:
    robots: int = 50
    steps: int = 1000
    seed: int = 0
    allocator: str = "hungarian"
    # Task arrivals: Poisson with `arrival_rate` tasks per step; if
    # `backlog` > 0 the queue is instead topped up to that size every step
    # (saturated regime, measures the maximum throughput).
    arrival_rate: float = 0.0
    backlog: int = 0
    service_time: int = 2
    battery: bool = False
    stall_prob: float = 0.0
    block_prob: float = 0.0
    layout: LayoutSpec = field(default_factory=LayoutSpec)


@dataclass
class SimResult:
    config: dict
    completed: int
    throughput: float  # tasks per step
    mean_latency: float | None
    p95_latency: float | None
    violations: int
    stall_events: int
    block_events: int
    stuck_events: int
    reassignments: int
    charges: int
    mean_plan_ms: float
    wall_s: float
    timeline: list[dict]


class Simulation:
    def __init__(self, cfg: SimConfig) -> None:
        self.cfg = cfg
        self.wh = make_warehouse(cfg.layout)
        self.grid = self.wh.grid
        self.rng = random.Random(cfg.seed)
        self.dist = DistanceOracle(self.grid)
        stations = set(self.wh.pack_stations) | set(self.wh.chargers)
        pick = [v for v in self.wh.pick_points if v not in stations]
        self.pick_points = pick
        start_cells = [v for v in self.grid.free_cells() if v not in stations]
        if cfg.robots > len(start_cells):
            raise ValueError("more robots than free cells")
        starts = self.rng.sample(start_cells, cfg.robots)
        self.robots = [Robot(id=i, pos=p) for i, p in enumerate(starts)]
        self.scheduler = Scheduler(
            self.robots,
            self.dist,
            chargers=self.wh.chargers,
            config=SchedulerConfig(allocator=cfg.allocator, service_time=cfg.service_time, battery_enabled=cfg.battery),
        )
        protected = set(self.wh.pick_points) | stations | set(self.wh.ship_docks)
        self.monitor = ExecutionMonitor(
            self.grid,
            cfg.robots,
            FaultModel(stall_prob=cfg.stall_prob, block_prob=cfg.block_prob, seed=cfg.seed + 1),
            protected_cells=protected,
        )
        self.planner = core.PIBT(self.grid, cfg.seed)
        self.next_task_id = 0
        self.t = 0

    def _new_task(self) -> Task:
        t = Task(
            id=self.next_task_id,
            pickup=self.rng.choice(self.pick_points),
            dropoff=self.rng.choice(self.wh.pack_stations),
            release=self.t,
        )
        self.next_task_id += 1
        return t

    def _arrivals(self) -> None:
        cfg = self.cfg
        if cfg.backlog > 0:
            while len(self.scheduler.pending) < cfg.backlog:
                self.scheduler.submit(self._new_task())
        elif cfg.arrival_rate > 0:
            # Poisson arrivals by inversion (stdlib only, reproducible).
            k, p, threshold = 0, 1.0, pow(2.718281828459045, -cfg.arrival_rate)
            while True:
                p *= self.rng.random()
                if p < threshold:
                    break
                k += 1
            for _ in range(k):
                self.scheduler.submit(self._new_task())

    def step(self) -> dict:
        pos = [r.pos for r in self.robots]
        if self.monitor.inject(pos):
            self.planner.set_blocked(self.monitor.blocked_cells())
        stalled = self.monitor.stalled()
        for i in self.monitor.long_stalled():
            if self.scheduler.release(self.robots[i]) is not None:
                self.monitor.stats.reassignments += 1
        self._arrivals()
        old_goals = [r.goal for r in self.robots]
        goals, fixed = self.scheduler.tick(self.t, stalled)
        for i, (a, b) in enumerate(zip(old_goals, goals, strict=True)):
            if a != b:
                self.monitor.goal_changed(i)
        t0 = time.perf_counter()
        nxt = self.planner.step(pos, goals, fixed)
        plan_ms = (time.perf_counter() - t0) * 1000.0
        self.monitor.check_step(self.t, pos, nxt, goals, self.dist)
        self.scheduler.after_move(nxt)
        self.t += 1
        return {"t": self.t, "plan_ms": plan_ms}

    def run(self, sample_every: int = 50) -> SimResult:
        w0 = time.perf_counter()
        plan_ms = 0.0
        timeline = []
        for _ in range(self.cfg.steps):
            info = self.step()
            plan_ms += info["plan_ms"]
            if self.t % sample_every == 0:
                states: dict[str, int] = {}
                for r in self.robots:
                    states[r.state.value] = states.get(r.state.value, 0) + 1
                timeline.append(
                    {
                        "t": self.t,
                        "completed": self.scheduler.stats.completed,
                        "pending": len(self.scheduler.pending),
                        "blocked": len(self.monitor.blocked),
                        "stalled": sum(self.monitor.stalled()),
                        "states": states,
                    }
                )
        lat = sorted(self.scheduler.stats.latencies)
        s = self.scheduler.stats
        m = self.monitor.stats
        cfg = asdict(self.cfg)
        return SimResult(
            config=cfg,
            completed=s.completed,
            throughput=s.completed / max(1, self.cfg.steps),
            mean_latency=(sum(lat) / len(lat)) if lat else None,
            p95_latency=float(lat[min(len(lat) - 1, int(0.95 * len(lat)))]) if lat else None,
            violations=m.violations,
            stall_events=m.stall_events,
            block_events=m.block_events,
            stuck_events=m.stuck_events,
            reassignments=m.reassignments,
            charges=s.charges,
            mean_plan_ms=plan_ms / max(1, self.cfg.steps),
            wall_s=time.perf_counter() - w0,
            timeline=timeline,
        )

    def robot_states(self) -> list[dict]:
        return [
            {"id": r.id, "xy": self.grid.xy(r.pos), "state": r.state.value, "battery": round(r.battery, 1)}
            for r in self.robots
        ]


def run(cfg: SimConfig) -> SimResult:
    return Simulation(cfg).run()


__all__ = ["SimConfig", "SimResult", "Simulation", "run", "RobotState"]
