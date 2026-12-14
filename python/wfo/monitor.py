"""Execution monitor and fault injection for the grid-world simulation.

The monitor sits between the planner and the (simulated) robots:

* it injects faults from a seeded :class:`FaultModel` - robots that stall for
  a few steps and aisle cells that become temporarily blocked;
* it tells the planner which robots must be treated as fixed and which cells
  are blocked, *before* the planner runs;
* after every executed step it re-checks the joint move with the C++ conflict
  checker (vertex, swap, invalid move, obstacle) and counts violations;
* it flags robots that make no progress towards their goal for a while and
  asks the scheduler to re-assign tasks of robots stalled for too long.
"""

from __future__ import annotations

import random
from collections.abc import Sequence
from dataclasses import dataclass, field

from wfo import core


@dataclass
class FaultModel:
    stall_prob: float = 0.0  # per robot per step
    stall_steps: tuple[int, int] = (5, 20)
    block_prob: float = 0.0  # per step: one random aisle cell becomes blocked
    block_steps: tuple[int, int] = (20, 60)
    max_blocked: int = 5
    seed: int = 0


@dataclass
class MonitorStats:
    steps: int = 0
    violations: int = 0
    stall_events: int = 0
    block_events: int = 0
    stuck_events: int = 0
    reassignments: int = 0
    violation_log: list[dict] = field(default_factory=list)


class ExecutionMonitor:
    def __init__(
        self,
        grid: core.Grid,
        n_robots: int,
        faults: FaultModel | None = None,
        protected_cells: Sequence[int] = (),
        stuck_after: int = 50,
        reassign_after: int = 15,
    ) -> None:
        self.grid = grid
        self.faults = faults or FaultModel()
        self.rng = random.Random(self.faults.seed)
        self.stall_left = [0] * n_robots
        self.stall_age = [0] * n_robots
        self.blocked: dict[int, int] = {}  # cell -> steps left
        self.protected = set(protected_cells)
        self.free_cells = [v for v in grid.free_cells() if v not in self.protected]
        self.stuck_after = stuck_after
        self.reassign_after = reassign_after
        self.no_progress = [0] * n_robots
        self.best_dist: list[int | None] = [None] * n_robots
        self.stats = MonitorStats()

    # --------------------------------------------------------- before plan
    def inject(self, positions: Sequence[int]) -> bool:
        """Advance fault timers and draw new faults. Returns True if the set of
        blocked cells changed (the planner must be told)."""
        f = self.faults
        for i in range(len(self.stall_left)):
            if self.stall_left[i] > 0:
                self.stall_left[i] -= 1
                self.stall_age[i] += 1
            else:
                self.stall_age[i] = 0
                if f.stall_prob > 0 and self.rng.random() < f.stall_prob:
                    self.stall_left[i] = self.rng.randint(*f.stall_steps)
                    self.stats.stall_events += 1
        changed = False
        for v in list(self.blocked):
            self.blocked[v] -= 1
            if self.blocked[v] <= 0:
                del self.blocked[v]
                changed = True
        if f.block_prob > 0 and len(self.blocked) < f.max_blocked and self.rng.random() < f.block_prob:
            occupied = set(positions)
            v = self.rng.choice(self.free_cells)
            if v not in occupied and v not in self.blocked:
                self.blocked[v] = self.rng.randint(*f.block_steps)
                self.stats.block_events += 1
                changed = True
        return changed

    def stalled(self) -> list[bool]:
        return [s > 0 for s in self.stall_left]

    def long_stalled(self) -> list[int]:
        """Robots stalled for at least ``reassign_after`` consecutive steps."""
        return [i for i, a in enumerate(self.stall_age) if a == self.reassign_after]

    def blocked_cells(self) -> list[int]:
        return sorted(self.blocked)

    # ---------------------------------------------------------- after move
    def check_step(self, t: int, pos: Sequence[int], nxt: Sequence[int], goals: Sequence[int], dist) -> int:
        """Validate the executed joint move; returns the number of violations."""
        self.stats.steps += 1
        paths = [[a, b] for a, b in zip(pos, nxt, strict=True)]
        conflicts = core.find_conflicts(self.grid, paths, False)
        blocked_entries = [i for i, v in enumerate(nxt) if v in self.blocked and v != pos[i]]
        stalled_moves = [i for i, s in enumerate(self.stall_left) if s > 0 and nxt[i] != pos[i]]
        n_viol = len(conflicts) + len(blocked_entries) + len(stalled_moves)
        if n_viol:
            self.stats.violations += n_viol
            if len(self.stats.violation_log) < 100:
                self.stats.violation_log.append(
                    {"t": t, "conflicts": conflicts, "blocked": blocked_entries, "stalled": stalled_moves}
                )
        for i, (v, g) in enumerate(zip(nxt, goals, strict=True)):
            d = dist(v, g)
            if v == g or self.best_dist[i] is None or d < self.best_dist[i]:
                self.best_dist[i] = d
                self.no_progress[i] = 0
            else:
                self.no_progress[i] += 1
                if self.no_progress[i] == self.stuck_after:
                    self.stats.stuck_events += 1
        return n_viol

    def goal_changed(self, i: int) -> None:
        self.best_dist[i] = None
        self.no_progress[i] = 0
