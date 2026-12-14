import itertools

import numpy as np
import pytest

from wfo.allocation import (
    ALLOCATORS,
    UNREACHABLE,
    Task,
    assignment_cost,
    cost_matrix,
    greedy,
    hungarian,
    ortools,
)


def brute_force(cost):
    r, c = cost.shape
    best = None
    if r <= c:
        for perm in itertools.permutations(range(c), r):
            v = sum(cost[i, perm[i]] for i in range(r))
            best = v if best is None else min(best, v)
    else:
        for perm in itertools.permutations(range(r), c):
            v = sum(cost[perm[j], j] for j in range(c))
            best = v if best is None else min(best, v)
    return best


@pytest.mark.parametrize("shape", [(3, 3), (4, 6), (6, 4), (5, 5), (1, 4)])
def test_optimal_allocators_match_brute_force(shape):
    rng = np.random.default_rng(0)
    for _ in range(20):
        cost = rng.integers(0, 50, size=shape)
        bf = brute_force(cost)
        for f in (hungarian, ortools):
            pairs = f(cost)
            assert len(pairs) == min(shape)
            assert len({i for i, _ in pairs}) == len(pairs)
            assert len({j for _, j in pairs}) == len(pairs)
            assert assignment_cost(cost, pairs) == bf
        assert assignment_cost(cost, greedy(cost)) >= bf


def test_greedy_can_be_suboptimal():
    cost = np.array([[1, 2], [2, 100]])
    assert assignment_cost(cost, greedy(cost)) == 101
    assert assignment_cost(cost, hungarian(cost)) == 4


def test_unreachable_pairs_are_dropped():
    cost = np.array([[UNREACHABLE, UNREACHABLE], [3, UNREACHABLE]])
    for f in ALLOCATORS.values():
        assert f(cost) == [(1, 0)]


def test_cost_matrix_uses_distances_and_age_bonus():
    def dist(u, v):
        return abs(u - v)

    tasks = [Task(0, pickup=5, dropoff=9, release=0), Task(1, pickup=2, dropoff=0, release=8)]
    c = cost_matrix([0, 10], tasks, dist, now=10, age_weight=1.0)
    assert c.tolist() == [[5 + 4 - 10, 2 + 2 - 2], [5 + 4 - 10, 8 + 2 - 2]]


def test_empty_inputs():
    empty = np.zeros((0, 3), dtype=np.int64)
    for f in ALLOCATORS.values():
        assert f(empty) == []
