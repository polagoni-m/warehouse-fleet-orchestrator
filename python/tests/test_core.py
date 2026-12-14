import random

import pytest

from wfo import core

SOLVERS = {
    "cbs": lambda g, s, t: core.cbs(g, s, t, 5.0),
    "pp": lambda g, s, t: core.prioritized(g, s, t, 5.0, 0),
    "pibt": lambda g, s, t: core.pibt_solve(g, s, t, 2000, 0),
    "lacam": lambda g, s, t: core.lacam(g, s, t, 5.0, 0),
}


def _instance(grid, n, seed):
    rng = random.Random(seed)
    cells = grid.free_cells()
    return rng.sample(cells, n), rng.sample(cells, n)


@pytest.mark.parametrize("algo", sorted(SOLVERS))
def test_solvers_return_conflict_free_paths(warehouse, algo):
    starts, goals = _instance(warehouse.grid, 20, 1)
    r = SOLVERS[algo](warehouse.grid, starts, goals)
    assert r.success, r.status
    assert core.find_conflicts(warehouse.grid, r.paths) == []
    assert [p[0] for p in r.paths] == starts
    assert [p[-1] for p in r.paths] == goals
    lb = sum(warehouse.grid.bfs(g)[s] for s, g in zip(starts, goals, strict=True))
    assert r.soc >= lb
    assert r.soc == core.sum_of_costs(r.paths)


def test_cbs_is_no_worse_than_other_solvers(warehouse):
    starts, goals = _instance(warehouse.grid, 12, 4)
    socs = {a: f(warehouse.grid, starts, goals).soc for a, f in SOLVERS.items()}
    assert all(socs["cbs"] <= v for v in socs.values()), socs


def test_conflict_checker_reports_types(open_grid):
    g = open_grid
    c = core.find_conflicts(g, [[0, 1], [1, 0]])
    assert [x["type"] for x in c] == ["edge"]
    c = core.find_conflicts(g, [[0, 1], [2, 1]])
    assert [x["type"] for x in c] == ["vertex"]
    c = core.find_conflicts(g, [[0, 2]])
    assert [x["type"] for x in c] == ["invalid_move"]


def test_invalid_instances_raise(open_grid):
    with pytest.raises(ValueError):
        core.cbs(open_grid, [0, 0], [1, 2], 1.0)
    with pytest.raises(ValueError):
        core.lacam(open_grid, [0, 1], [2, 2], 1.0)


def test_pibt_step_api_respects_fixed_and_blocked(open_grid):
    g = open_grid
    p = core.PIBT(g, 0)
    p.set_blocked([g.id(2, 0)])
    assert p.blocked_cells == [g.id(2, 0)]
    pos = [g.id(0, 0), g.id(5, 3)]
    goals = [g.id(5, 0), g.id(0, 3)]
    for _ in range(20):
        nxt = p.step(pos, goals, [0, 1])
        assert nxt[1] == pos[1]
        assert g.id(2, 0) not in nxt
        pos = nxt
    assert pos[0] == goals[0]
