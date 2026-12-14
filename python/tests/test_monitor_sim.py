import pytest

from wfo import core
from wfo.layout import DistanceOracle
from wfo.monitor import ExecutionMonitor, FaultModel
from wfo.sim import SimConfig, Simulation, run


def test_monitor_detects_injected_violation():
    g = core.Grid.from_strings(["....", "...."])
    m = ExecutionMonitor(g, 2)
    dist = DistanceOracle(g)
    assert m.check_step(0, [0, 1], [1, 0], [1, 0], dist) == 1  # swap
    assert m.check_step(1, [0, 2], [1, 1], [1, 1], dist) == 1  # vertex
    assert m.check_step(2, [0, 2], [1, 3], [1, 3], dist) == 0
    assert m.stats.violations == 2


def test_fault_model_is_seeded():
    g = core.Grid.from_strings(["......"] * 4)
    runs = []
    for _ in range(2):
        m = ExecutionMonitor(g, 5, FaultModel(stall_prob=0.1, block_prob=0.3, seed=3))
        trace = []
        for _ in range(50):
            m.inject([0, 1, 2, 3, 4])
            trace.append((tuple(m.stalled()), tuple(m.blocked_cells())))
        runs.append(trace)
    assert runs[0] == runs[1]
    assert any(any(s) for s, _ in runs[0])
    assert any(b for _, b in runs[0])


def test_simulation_is_deterministic():
    a = run(SimConfig(robots=30, steps=300, seed=5, backlog=60))
    b = run(SimConfig(robots=30, steps=300, seed=5, backlog=60))
    assert a.completed == b.completed > 0
    assert a.timeline == b.timeline


@pytest.mark.parametrize("allocator", ["hungarian", "ortools", "greedy"])
def test_simulation_with_faults_has_no_violations(allocator):
    r = run(
        SimConfig(
            robots=60, steps=600, seed=2, allocator=allocator, arrival_rate=0.4, stall_prob=0.003, block_prob=0.05
        )
    )
    assert r.violations == 0
    assert r.completed > 50
    assert r.stall_events > 0 and r.block_events > 0


def test_battery_run_charges():
    sim = Simulation(SimConfig(robots=20, steps=800, seed=1, backlog=40, battery=True))
    sim.scheduler.cfg.battery_per_move = 0.5
    res = sim.run()
    assert res.charges > 0
    assert res.violations == 0
    assert len(sim.robot_states()) == 20
