"""Task allocation: assign idle robots to pending tasks.

Three allocators share one interface ``allocate(robots, tasks, cost) -> pairs``:

* ``hungarian``: optimal linear assignment (SciPy's Jonker-Volgenant
  implementation of ``linear_sum_assignment``) on a robot x task cost matrix;
* ``ortools``: the same optimum computed with OR-Tools'
  ``SimpleLinearSumAssignment`` (min-cost flow based), used as a cross-check;
* ``greedy``: oldest task first, nearest free robot; the usual baseline.

The cost of giving task ``k`` to robot ``r`` is the travel time from the
robot to the pickup plus pickup to drop-off, minus an ageing bonus so that
old tasks are not starved.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import linear_sum_assignment

UNREACHABLE = 10**6


@dataclass
class Task:
    id: int
    pickup: int
    dropoff: int
    release: int
    assigned_to: int | None = None
    picked_at: int | None = None
    done_at: int | None = None
    meta: dict = field(default_factory=dict)


def cost_matrix(
    robot_cells: Sequence[int],
    tasks: Sequence[Task],
    dist: Callable[[int, int], int],
    now: int = 0,
    age_weight: float = 0.0,
) -> np.ndarray:
    """Rows = robots, columns = tasks; integer travel-time costs."""
    c = np.zeros((len(robot_cells), len(tasks)), dtype=np.int64)
    for j, t in enumerate(tasks):
        leg = dist(t.pickup, t.dropoff)
        bonus = int(age_weight * max(0, now - t.release))
        for i, r in enumerate(robot_cells):
            d = dist(r, t.pickup)
            c[i, j] = UNREACHABLE if d >= UNREACHABLE or leg >= UNREACHABLE else d + leg - bonus
    return c


def hungarian(cost: np.ndarray) -> list[tuple[int, int]]:
    """Optimal assignment of min(rows, cols) pairs; returns (row, col) pairs."""
    if cost.size == 0:
        return []
    rows, cols = linear_sum_assignment(cost)
    return [(int(r), int(c)) for r, c in zip(rows, cols, strict=True) if cost[r, c] < UNREACHABLE]


def ortools(cost: np.ndarray) -> list[tuple[int, int]]:
    """Optimal assignment via OR-Tools. Pads to a square matrix with zero-cost
    dummy rows/columns (OR-Tools requires a perfect matching)."""
    from ortools.graph.python import linear_sum_assignment as lsa

    if cost.size == 0:
        return []
    n_r, n_c = cost.shape
    n = max(n_r, n_c)
    solver = lsa.SimpleLinearSumAssignment()
    for i in range(n):
        for j in range(n):
            real = i < n_r and j < n_c
            solver.add_arc_with_cost(i, j, int(cost[i, j]) if real else 0)
    if solver.solve() != solver.OPTIMAL:
        raise RuntimeError("OR-Tools assignment failed")
    out = []
    for i in range(n_r):
        j = solver.right_mate(i)
        if j < n_c and cost[i, j] < UNREACHABLE:
            out.append((i, j))
    return out


def greedy(cost: np.ndarray) -> list[tuple[int, int]]:
    """Columns are assumed sorted oldest first: each task takes the cheapest
    still-free robot."""
    if cost.size == 0:
        return []
    free = set(range(cost.shape[0]))
    out = []
    for j in range(cost.shape[1]):
        if not free:
            break
        i = min(free, key=lambda r: (cost[r, j], r))
        if cost[i, j] >= UNREACHABLE:
            continue
        free.remove(i)
        out.append((i, j))
    return out


ALLOCATORS: dict[str, Callable[[np.ndarray], list[tuple[int, int]]]] = {
    "hungarian": hungarian,
    "ortools": ortools,
    "greedy": greedy,
}


def assignment_cost(cost: np.ndarray, pairs: Sequence[tuple[int, int]]) -> int:
    return int(sum(cost[i, j] for i, j in pairs))
