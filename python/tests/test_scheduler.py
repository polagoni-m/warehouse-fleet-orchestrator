from wfo import core
from wfo.allocation import Task
from wfo.layout import DistanceOracle
from wfo.scheduler import Robot, RobotState, Scheduler, SchedulerConfig


def _drive(sched, planner, steps, stalled=None):
    for t in range(steps):
        pos = [r.pos for r in sched.robots]
        goals, fixed = sched.tick(t, stalled)
        nxt = planner.step(pos, goals, fixed)
        sched.after_move(nxt)


def test_robot_completes_pickup_and_dropoff():
    g = core.Grid.from_strings(["........", "........"])
    dist = DistanceOracle(g)
    robots = [Robot(0, g.id(0, 0))]
    s = Scheduler(robots, dist, config=SchedulerConfig(service_time=2))
    s.submit(Task(0, pickup=g.id(5, 0), dropoff=g.id(2, 1), release=0))
    _drive(s, core.PIBT(g, 0), 30)
    assert s.stats.completed == 1
    assert robots[0].state == RobotState.IDLE
    task = s.done[0]
    assert task.picked_at is not None and task.done_at > task.picked_at
    # 5 moves to pickup + 2 service + 4 moves to drop-off + 2 service
    assert task.done_at - task.release <= 5 + 2 + 4 + 2 + 2


def test_allocator_prefers_close_robot():
    g = core.Grid.from_strings(["..........", ".........."])
    dist = DistanceOracle(g)
    robots = [Robot(0, g.id(0, 0)), Robot(1, g.id(9, 0))]
    s = Scheduler(robots, dist)
    s.submit(Task(0, pickup=g.id(8, 1), dropoff=g.id(9, 1), release=0))
    s.tick(0)
    assert robots[1].state == RobotState.TO_PICKUP
    assert robots[0].state == RobotState.IDLE


def test_low_battery_goes_to_charger_and_recovers():
    g = core.Grid.from_strings(["......", "......"])
    dist = DistanceOracle(g)
    r = Robot(0, g.id(0, 0), battery=10.0)
    s = Scheduler([r], dist, chargers=[g.id(5, 1)], config=SchedulerConfig(battery_enabled=True, charge_rate=30.0))
    s.submit(Task(0, pickup=g.id(3, 0), dropoff=g.id(4, 0), release=0))
    s.tick(0)
    assert r.state == RobotState.TO_CHARGER  # charging wins over the pending task
    _drive(s, core.PIBT(g, 0), 20)
    assert s.stats.charges == 1
    assert r.battery > 90.0
    _drive(s, core.PIBT(g, 0), 30)
    assert s.stats.completed == 1


def test_release_returns_task_to_front_of_queue():
    g = core.Grid.from_strings(["......"])
    r = Robot(0, g.id(0, 0))
    s = Scheduler([r], DistanceOracle(g))
    s.submit(Task(0, pickup=g.id(5, 0), dropoff=g.id(4, 0), release=0))
    s.submit(Task(1, pickup=g.id(3, 0), dropoff=g.id(4, 0), release=0))
    s.tick(0, stalled=[False])
    assert r.task is not None
    taken = r.task.id
    assert s.release(r).id == taken
    assert s.pending[0].id == taken
    assert r.state == RobotState.IDLE
    # stalled robots are not given new work
    s.tick(1, stalled=[True])
    assert r.task is None
