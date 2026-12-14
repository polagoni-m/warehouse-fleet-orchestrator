"""Lifelong task scheduler: robot state machine, battery and goal selection.

Each tick the scheduler

1. advances robots that reached their current goal (pickup -> drop-off ->
   idle, or charger -> charging -> idle) and counts down service timers;
2. sends idle robots with a low battery to the nearest free charger;
3. assigns the remaining idle robots to pending tasks with an allocator from
   :mod:`wfo.allocation` (only the oldest ``window`` tasks are considered);
4. returns the goal of every robot and the mask of robots that must not move
   this tick (servicing, charging) for the PIBT planner.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from enum import StrEnum

from wfo.allocation import ALLOCATORS, Task, cost_matrix


class RobotState(StrEnum):
    IDLE = "idle"
    TO_PICKUP = "to_pickup"
    PICKING = "picking"
    TO_DROPOFF = "to_dropoff"
    DROPPING = "dropping"
    TO_CHARGER = "to_charger"
    CHARGING = "charging"


@dataclass
class Robot:
    id: int
    pos: int
    state: RobotState = RobotState.IDLE
    task: Task | None = None
    goal: int = -1
    timer: int = 0
    battery: float = 100.0
    charger: int | None = None
    moves: int = 0

    def __post_init__(self) -> None:
        if self.goal < 0:
            self.goal = self.pos


@dataclass
class SchedulerConfig:
    allocator: str = "hungarian"
    window: int = 64  # pending tasks considered per allocation round
    age_weight: float = 0.5  # cost bonus per step a task has waited
    service_time: int = 2  # steps spent at pickup and at drop-off
    battery_enabled: bool = False
    battery_per_move: float = 0.1
    battery_per_wait: float = 0.02
    battery_low: float = 20.0
    charge_rate: float = 2.0


@dataclass
class SchedulerStats:
    completed: int = 0
    assigned: int = 0
    charges: int = 0
    reassigned: int = 0
    latencies: list[int] = field(default_factory=list)


class Scheduler:
    def __init__(
        self,
        robots: Sequence[Robot],
        dist: Callable[[int, int], int],
        chargers: Sequence[int] = (),
        config: SchedulerConfig | None = None,
    ) -> None:
        self.robots = list(robots)
        self.dist = dist
        self.chargers = list(chargers)
        self.cfg = config or SchedulerConfig()
        if self.cfg.allocator not in ALLOCATORS:
            raise ValueError(f"unknown allocator {self.cfg.allocator!r}")
        self.allocate = ALLOCATORS[self.cfg.allocator]
        self.pending: deque[Task] = deque()
        self.done: list[Task] = []
        self.stats = SchedulerStats()

    # ------------------------------------------------------------- tasks
    def submit(self, task: Task) -> None:
        self.pending.append(task)

    def release(self, robot: Robot) -> Task | None:
        """Take an un-picked task away from a robot (e.g. it is stalled) and
        put it back at the front of the queue."""
        t = robot.task
        if t is None or robot.state not in (RobotState.TO_PICKUP,):
            return None
        t.assigned_to = None
        robot.task = None
        robot.state = RobotState.IDLE
        robot.goal = robot.pos
        self.pending.appendleft(t)
        self.stats.reassigned += 1
        return t

    # -------------------------------------------------------------- tick
    def tick(self, now: int, stalled: Sequence[bool] | None = None) -> tuple[list[int], list[int]]:
        stalled = stalled or [False] * len(self.robots)
        for r in self.robots:
            self._advance(r, now)
        self._send_to_chargers(stalled)
        self._assign(now, stalled)
        goals = [r.goal for r in self.robots]
        fixed = [
            1 if (stalled[i] or r.state in (RobotState.PICKING, RobotState.DROPPING, RobotState.CHARGING)) else 0
            for i, r in enumerate(self.robots)
        ]
        return goals, fixed

    def after_move(self, new_pos: Sequence[int]) -> None:
        for r, p in zip(self.robots, new_pos, strict=True):
            moved = p != r.pos
            r.moves += int(moved)
            if self.cfg.battery_enabled and r.state != RobotState.CHARGING:
                r.battery = max(0.0, r.battery - (self.cfg.battery_per_move if moved else self.cfg.battery_per_wait))
            r.pos = p

    def _advance(self, r: Robot, now: int) -> None:
        cfg = self.cfg
        if r.state in (RobotState.PICKING, RobotState.DROPPING):
            r.timer -= 1
            if r.timer > 0:
                return
            if r.state == RobotState.PICKING:
                r.state = RobotState.TO_DROPOFF
                r.goal = r.task.dropoff
            else:
                t = r.task
                t.done_at = now
                self.done.append(t)
                self.stats.completed += 1
                self.stats.latencies.append(now - t.release)
                r.task = None
                r.state = RobotState.IDLE
                r.goal = r.pos
            return
        if r.state == RobotState.CHARGING:
            r.battery = min(100.0, r.battery + cfg.charge_rate)
            if r.battery >= 100.0:
                r.state = RobotState.IDLE
                r.charger = None
                r.goal = r.pos
            return
        if r.pos != r.goal:
            return
        if r.state == RobotState.TO_PICKUP:
            r.task.picked_at = now
            r.state = RobotState.PICKING
            r.timer = cfg.service_time
            if r.timer <= 0:
                self._advance(r, now)
        elif r.state == RobotState.TO_DROPOFF:
            r.state = RobotState.DROPPING
            r.timer = cfg.service_time
            if r.timer <= 0:
                self._advance(r, now)
        elif r.state == RobotState.TO_CHARGER:
            r.state = RobotState.CHARGING
            self.stats.charges += 1

    def _send_to_chargers(self, stalled: Sequence[bool]) -> None:
        if not self.cfg.battery_enabled or not self.chargers:
            return
        taken = {r.charger for r in self.robots if r.charger is not None}
        for i, r in enumerate(self.robots):
            if r.state != RobotState.IDLE or stalled[i] or r.battery >= self.cfg.battery_low:
                continue
            free = [c for c in self.chargers if c not in taken]
            if not free:
                return
            c = min(free, key=lambda v: (self.dist(r.pos, v), v))
            taken.add(c)
            r.charger = c
            r.state = RobotState.TO_CHARGER
            r.goal = c

    def _assign(self, now: int, stalled: Sequence[bool]) -> None:
        idle = [r for i, r in enumerate(self.robots) if r.state == RobotState.IDLE and not stalled[i]]
        if not idle or not self.pending:
            return
        window = [self.pending[k] for k in range(min(len(self.pending), max(self.cfg.window, len(idle))))]
        cost = cost_matrix([r.pos for r in idle], window, self.dist, now, self.cfg.age_weight)
        pairs = self.allocate(cost)
        chosen = set()
        for i, j in pairs:
            r, t = idle[i], window[j]
            t.assigned_to = r.id
            r.task = t
            r.state = RobotState.TO_PICKUP
            r.goal = t.pickup
            chosen.add(t.id)
            self.stats.assigned += 1
        if chosen:
            self.pending = deque(t for t in self.pending if t.id not in chosen)
