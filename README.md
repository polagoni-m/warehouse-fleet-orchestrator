# warehouse-fleet-orchestrator

![LaCAM solving a 200-robot grid-world warehouse instance](docs/media/demo.gif)

*Grid-world warehouse simulation (60 x 29 generated layout, no physics): the repo's C++ LaCAM multi-agent path finder solving one random instance with 200 robots (seed 1; solved in 21 s with a 30 s limit, makespan 565, 0 conflicts); paths dumped by a small scratch driver linked against the repo's `wfo_core` sources, long tail sped up. Hollow squares = unreached goals, grey = robot at its goal.*

Multi-robot fleet orchestration for a **grid-world warehouse simulation**: a C++17
multi-agent path finding (MAPF) core (CBS, prioritized planning, PIBT, LaCAM and a
conflict checker) exposed to Python through pybind11, plus a Python layer for task
allocation, lifelong scheduling, execution monitoring with fault injection, a
discrete-time simulator and a small FastAPI + SQLAlchemy service.

Everything runs in simulation on a generated 60 x 29 grid, with no robot middleware
and no physics: robots occupy one cell and move to a 4-neighbour cell (or wait) in
each discrete time step.

## Architecture

```
                 +--------------------------- Python (python/wfo) ---------------------------+
 HTTP  --->      | service/      FastAPI app: /solve, /runs, /warehouse; SQLAlchemy models   |
                 |               (SQLite by default, Postgres via WFO_DATABASE_URL)           |
                 |                                                                           |
                 | sim.py        tick loop: faults -> scheduler -> PIBT step -> monitor -> move|
                 | scheduler.py  robot state machine (pickup, drop-off, charging), battery   |
                 | allocation.py optimal assignment (SciPy), OR-Tools cross-check, greedy    |
                 | monitor.py    stalls / blocked cells, per-step conflict re-check, re-assign|
                 | layout.py     warehouse spec, cached BFS distance oracle                  |
                 +-------------------------------------+-------------------------------------+
                                                       | pybind11 (_wfo_core, GIL released)
                 +------------------------------- C++ core (cpp/) ---------------------------+
                 | grid.cpp       4-connected grid, BFS, warehouse generator                 |
                 | conflicts.cpp  vertex / swap / invalid-move / obstacle checker, SoC        |
                 | astar.cpp      space-time A* with constraint + conflict-avoidance tables  |
                 | cbs.cpp        Conflict-Based Search, prioritized planning                |
                 | pibt.cpp       PIBT single-step planner (lifelong), one-shot driver       |
                 | lacam.cpp      LaCAM search over configurations with PIBT successors      |
                 | cli.cpp        wfo_cli: solve one random instance, print JSON             |
                 +---------------------------------------------------------------------------+
```

The generated warehouse (default parameters) has 8 x 8 shelf blocks of 2 x 5 cells,
one-cell-wide aisles between block rows, two-cell cross aisles, pack stations on the
left wall and chargers on the bottom wall; 1100 of its 1740 cells are free.

## Algorithms

| Solver | Kind | Guarantees | Used for |
|---|---|---|---|
| **CBS** (Sharon et al. 2015) | two-level best-first search: high level branches on the first conflict with one constraint per agent; low level is space-time A* | optimal sum-of-costs, complete for solvable instances (given time) | small one-shot instances, ground truth |
| **Prioritized planning** | agents plan in sequence; earlier paths become moving obstacles and their goals become permanent obstacles; random restarts of the order | none (incomplete, suboptimal) | fast one-shot baseline |
| **PIBT** (Okumura et al. 2019/2022) | one time step at a time: agents in priority order pick the neighbour closest to their goal; if it is occupied the occupant inherits the priority and must move first, backtracking on failure | each step is conflict-free; in lifelong use with a biconnected map, every agent reaches its goal eventually | lifelong fleet control |
| **LaCAM** (Okumura 2023) | depth-first search over joint configurations; PIBT generates each successor under lazily added "agent i goes to v" constraints | complete for one-shot MAPF (reports infeasible after exhausting reachable configurations), suboptimal | one-shot instances that PIBT alone livelocks on |

Conflict model: two agents may not occupy the same cell at the same time (vertex
conflict) or traverse the same edge in opposite directions (swap conflict). Following
an agent into the cell it is leaving and rotations are allowed. An agent waits at its
goal forever after its last move; its cost is the time of its last arrival there.

Other details:

* Space-time A* returns a path that can rest at the goal forever (it waits until the
  last vertex constraint on the goal has passed). States beyond the last constrained
  time are merged, so the search stays finite. A conflict-avoidance table breaks f-ties
  towards paths that collide with fewer other agents.
* The C++ conflict checker re-validates every solver output in the tests and in the
  benchmark, and the Python monitor re-checks every executed simulation step.
* Allocation cost of task k for robot r = d(r, pickup) + d(pickup, drop-off) minus an
  ageing bonus of 0.5 per step waited, using exact BFS distances; only the 64 oldest
  pending tasks are considered per round.

### Testing

* **CBS optimality**: CBS's sum-of-costs is compared with an exhaustive joint-state
  Dijkstra on random 2-3-agent instances on small maps (the test requires at least
  40 compared instances; infeasible ones must be reported as unsolved).
* **LaCAM completeness**: on random small instances LaCAM must succeed exactly when the
  exhaustive search finds a solution, and return `infeasible` otherwise.
* **PIBT liveness**: lifelong runs on a ring map and a small warehouse; every agent must
  reach at least 3 goals and every step must be conflict-free. A test documents the
  one-shot livelock (two agents that must swap order inside a one-cell corridor).
* **Conflict checker**: hand-written cases (vertex, swap, following, rotation, goal
  blocking, invalid moves, obstacles) plus a randomized cross-check against a naive
  O(n^2 T) reference on 500 random plans of 2-4 agents: on every plan both must agree on
  whether a conflict exists, and on the 2-agent plans the reported (type, agents, time)
  sets must be identical.
* **Python**: allocators against brute-force assignment, scheduler state machine and
  battery handling, fault model determinism, the monitor detecting injected swap and
  vertex violations, zero violations in simulation with faults, service endpoints and
  input validation against a temporary SQLite file.

29 GoogleTest cases, 2 ctest checks of `wfo_cli` argument handling and 47 pytest cases;
`scripts/ci_local.sh` runs everything.

## Results

All numbers below are copied from `results/one_shot_summary.md` and
`results/lifelong_summary.md`, which `benchmarks/report.py` generates from the raw
per-run CSV files in `results/`. Machine (from `results/machine_one_shot.json`): AMD
Ryzen 5 8645HS (12 logical CPUs), WSL2 Ubuntu 24.04, GCC 13.3, Release build, Python
3.12; 4 benchmark worker processes ran in parallel. Seeds are fixed (see the JSON files).

### One-shot MAPF (10 random instances per point, 10 s time limit)

Instances: distinct random starts and goals among the free cells of the default
warehouse. Once an algorithm solved 0 % at some size, larger sizes were skipped for it.
Every reported solution passed the conflict checker.

Success rate:

| agents | CBS | PP | PIBT | LaCAM |
|---:|---:|---:|---:|---:|
| 5 | 100 % | 100 % | 100 % | 100 % |
| 10 | 100 % | 100 % | 100 % | 100 % |
| 20 | 100 % | 100 % | 100 % | 100 % |
| 30 | 50 % | 100 % | 80 % | 100 % |
| 40 | 50 % | 100 % | 70 % | 100 % |
| 50 | 0 % | 100 % | 50 % | 100 % |
| 60 | skipped | 100 % | 70 % | 100 % |
| 80 | skipped | 100 % | 20 % | 100 % |
| 100 | skipped | 100 % | 40 % | 100 % |
| 150 | skipped | 100 % | 0 % | 80 % |
| 200 | skipped | 100 % | skipped | 50 % |

Median runtime of solved instances (ms):

| agents | CBS | PP | PIBT | LaCAM |
|---:|---:|---:|---:|---:|
| 5 | 0.2 | 0.2 | 0.2 | 0.2 |
| 10 | 0.5 | 0.4 | 0.3 | 0.3 |
| 20 | 3.8 | 3.0 | 0.6 | 0.6 |
| 30 | 16.2 | 6.6 | 1.1 | 1.0 |
| 40 | 1298.1 | 9.9 | 1.0 | 1.2 |
| 50 | - | 17.6 | 1.9 | 4.4 |
| 60 | skipped | 24.8 | 2.3 | 1.6 |
| 80 | skipped | 44.3 | 2.9 | 38.4 |
| 100 | skipped | 64.2 | 3.9 | 64.0 |
| 150 | skipped | 275.7 | - | 750.3 |
| 200 | skipped | 1477.6 | skipped | 1324.6 |

Mean sum-of-costs / lower bound (sum of individual shortest paths), solved instances:

| agents | CBS | PP | PIBT | LaCAM |
|---:|---:|---:|---:|---:|
| 5 | 1.003 | 1.055 | 1.037 | 1.038 |
| 10 | 1.001 | 1.060 | 1.041 | 1.044 |
| 20 | 1.001 | 1.073 | 1.115 | 1.100 |
| 30 | 1.003 | 1.113 | 1.195 | 1.219 |
| 40 | 1.005 | 1.148 | 1.255 | 1.287 |
| 50 | - | 1.177 | 1.306 | 1.339 |
| 60 | skipped | 1.181 | 1.371 | 1.335 |
| 80 | skipped | 1.241 | 1.425 | 1.475 |
| 100 | skipped | 1.268 | 1.553 | 1.643 |
| 150 | skipped | 1.295 | - | 2.171 |
| 200 | skipped | 1.403 | skipped | 2.452 |

Mean makespan, solved instances:

| agents | CBS | PP | PIBT | LaCAM |
|---:|---:|---:|---:|---:|
| 5 | 53.2 | 53.2 | 53.2 | 53.2 |
| 10 | 60.7 | 60.7 | 60.7 | 60.7 |
| 20 | 67.2 | 67.2 | 69.8 | 67.2 |
| 30 | 69.4 | 70.4 | 72.0 | 73.8 |
| 40 | 67.0 | 68.1 | 75.6 | 78.4 |
| 50 | - | 69.7 | 75.6 | 82.2 |
| 60 | skipped | 70.2 | 82.0 | 76.3 |
| 80 | skipped | 74.0 | 85.0 | 98.5 |
| 100 | skipped | 74.7 | 92.8 | 121.2 |
| 150 | skipped | 77.3 | - | 227.6 |
| 200 | skipped | 88.6 | skipped | 260.4 |

On the instances CBS solved, the sum-of-costs ratio to the CBS optimum at 40 agents was
1.137 (PP), 1.217 (PIBT) and 1.240 (LaCAM) (`results/one_shot_summary.md`).

![one-shot](results/one_shot.png)

Reading the numbers:

* CBS is optimal (SoC/LB at most 1.005) but this plain version (no bypassing, no
  cardinal-conflict prioritisation, no symmetry reasoning) stops scaling at 30-40 agents
  on this map: one-cell aisles create many equal-cost conflict resolutions.
* Prioritized planning solved every instance of this benchmark and has the best
  solution quality after CBS. Its median runtime grows from 3.0 ms at 20 agents to
  1,478 ms at 200, and it has no completeness guarantee.
* One-shot PIBT has a median of 3.9 ms or less up to 100 agents, the lowest of the four
  at 80 and 100, but it fails more often as density grows: agents that have
  to swap order inside a one-cell aisle livelock, so not all agents are at their goals at
  the same time within 3000 steps.
* LaCAM fixes exactly that failure mode (100 % up to 100 agents) at the cost of longer,
  lower-quality solutions at high density. Its runtime grows fastest from 100 to 150
  agents (64 to 750 ms, against 64 to 276 ms for prioritized planning; medians of solved
  instances only). This implementation is the original LaCAM
  without the later LaCAM* refinements, and it timed out on half of the 200-agent
  instances.
* Every CBS and LaCAM failure in this benchmark is a 10 s timeout (PIBT failures hit the
  3000-step cap), so the CBS and LaCAM success rates near their limits depend on machine
  speed and load: a rerun can solve a different number of those instances. The instances,
  the PIBT outcomes and the costs of a given solved instance are fixed by the seeds.

### Lifelong operation (PIBT, 2000 steps, 3 seeds)

Each task: drive to a random pick point next to a shelf, 2 steps of service, drive to a
random pack station on the left wall, 2 steps of service. Throughput = completed tasks
per time step. Latency = completion time minus task release time (it includes queueing).

Saturated queue (always 2 x fleet size tasks waiting), Hungarian vs greedy allocation:

| allocator | robots | throughput (tasks/step) | per robot | violations | PIBT ms/step |
|---|---:|---:|---:|---:|---:|
| greedy | 10 | 0.120 ± 0.001 | 0.0120 | 0 | 0.007 |
| hungarian | 10 | 0.125 ± 0.001 | 0.0125 | 0 | 0.007 |
| greedy | 25 | 0.277 ± 0.004 | 0.0111 | 0 | 0.014 |
| hungarian | 25 | 0.292 ± 0.002 | 0.0117 | 0 | 0.015 |
| greedy | 50 | 0.502 ± 0.002 | 0.0100 | 0 | 0.033 |
| hungarian | 50 | 0.528 ± 0.002 | 0.0106 | 0 | 0.030 |
| greedy | 75 | 0.679 ± 0.011 | 0.0091 | 0 | 0.044 |
| hungarian | 75 | 0.706 ± 0.009 | 0.0094 | 0 | 0.041 |
| greedy | 100 | 0.824 ± 0.011 | 0.0082 | 0 | 0.046 |
| hungarian | 100 | 0.854 ± 0.007 | 0.0085 | 0 | 0.049 |
| greedy | 150 | 1.025 ± 0.009 | 0.0068 | 0 | 0.070 |
| hungarian | 150 | 1.050 ± 0.004 | 0.0070 | 0 | 0.070 |
| greedy | 200 | 1.127 ± 0.007 | 0.0056 | 0 | 0.096 |
| hungarian | 200 | 1.160 ± 0.004 | 0.0058 | 0 | 0.100 |

Poisson arrivals at 0.5 tasks/step:

| allocator | robots | throughput (tasks/step) | mean latency | p95 latency |
|---|---:|---:|---:|---:|
| greedy | 25 | 0.277 ± 0.008 | 467.4 | 862.0 |
| hungarian | 25 | 0.298 ± 0.009 | 417.4 | 823.3 |
| greedy | 50 | 0.473 ± 0.011 | 114.4 | 192.7 |
| hungarian | 50 | 0.477 ± 0.014 | 103.5 | 207.7 |
| greedy | 100 | 0.483 ± 0.016 | 90.1 | 153.7 |
| hungarian | 100 | 0.482 ± 0.016 | 90.4 | 153.0 |

Faults (saturated queue, Hungarian; robot stalls with probability 0.002 per robot-step
for 5-20 steps; with probability 0.05 per step a random free cell that is not a pick
point, station or dock and is not occupied becomes blocked for 20-60 steps, at most 5 at
a time; event counts are summed over the 3 seeds):

| robots | throughput (tasks/step) | violations | stalls | blocks | reassigned | PIBT ms/step |
|---:|---:|---:|---:|---:|---:|---:|
| 50 | 0.500 ± 0.002 | 0 | 589 | 300 | 90 | 0.102 |
| 100 | 0.791 ± 0.014 | 0 | 1210 | 272 | 204 | 0.169 |
| 150 | 0.948 ± 0.003 | 0 | 1820 | 265 | 326 | 0.243 |

![lifelong](results/lifelong_throughput.png)

Reading the numbers:

* Without faults, throughput keeps rising up to 200 robots (1.16 tasks/step), but throughput per robot falls from 0.0125
  (10 robots) to 0.0058 (200 robots, Hungarian): congestion in the one-cell aisles and
  at the few pack stations.
* Optimal assignment beats greedy on throughput and mean latency at every fleet size in
  the saturated case (for example 0.528 vs 0.502 tasks/step and 259.5 vs 275.0 steps at
  50 robots). Greedy has the lower p95 latency (357.7 vs 443.0 steps at 50 robots; all
  sizes in `results/lifelong_summary.md`). With Poisson arrivals, 25 robots cannot keep
  up with 0.5 tasks/step (the queue and the latency grow); at 100 robots both allocators
  serve the arrival rate and perform the same.
* In the separate fault runs (50 to 150 robots), throughput at 100 robots drops from 0.854 to 0.791 tasks/step
  and the monitor recorded 0 conflict violations in every run.
* PIBT needs well under 1 ms per step for 200 robots in these runs.

## How to run

Requirements (Ubuntu 24.04): `cmake g++ libgtest-dev clang-format-18`, Python 3.11+.

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt

scripts/build.sh                  # C++ library, wfo_cli, wfo_tests, python/wfo/_wfo_core*.so
build/wfo_tests                   # GoogleTest
.venv/bin/pytest -q               # Python tests
scripts/ci_local.sh               # format check, lint, -Werror build, all tests, benchmark smoke test

build/wfo_cli lacam 100 7         # solve one random 100-agent instance (cbs | pp | pibt | lacam)
```

Benchmarks (regenerate `results/`):

```bash
PYTHONPATH=python:benchmarks .venv/bin/python benchmarks/one_shot.py --out results
PYTHONPATH=python:benchmarks .venv/bin/python benchmarks/lifelong.py --out results
PYTHONPATH=python:benchmarks .venv/bin/python benchmarks/report.py --out results
```

Python API:

```python
from wfo import core
from wfo.sim import SimConfig, run

wh = core.make_warehouse(core.WarehouseParams())
r = core.cbs(wh.grid, starts=[wh.grid.id(3, 0)], goals=[wh.grid.id(10, 0)], time_limit_s=1.0)
res = run(SimConfig(robots=50, steps=1000, backlog=100, stall_prob=0.002))
print(res.throughput, res.violations)
```

Service (SQLite file `wfo.db` by default; set `WFO_DATABASE_URL`, e.g.
`postgresql+psycopg://user:pw@localhost/wfo`, to use Postgres):

```bash
PYTHONPATH=python .venv/bin/uvicorn wfo.service.app:app --port 8000
curl -s localhost:8000/health
curl -s -X POST localhost:8000/solve -H 'content-type: application/json' \
  -d '{"algorithm":"cbs","starts":[[3,0],[10,0]],"goals":[[10,0],[3,0]]}'
curl -s -X POST localhost:8000/runs -H 'content-type: application/json' \
  -d '{"robots":50,"steps":1000,"stall_prob":0.002}'
```

## Repository layout

```
cpp/include/wfo/   public headers (grid.hpp, mapf.hpp)
cpp/src/           solvers, CLI, pybind11 bindings
cpp/tests/         GoogleTest suites (+ brute-force reference)
python/wfo/        Python package (allocation, scheduler, monitor, sim, service)
python/tests/      pytest suites
benchmarks/        one-shot and lifelong benchmarks, report generator
results/           raw CSVs, summaries, plots, machine info
scripts/           build.sh, ci_local.sh
```

## Limitations

* **Grid-world simulation only.** Unit-time moves on a 4-connected grid,
  no kinematics, acceleration, rotation time, localization error or communication delay.
  Execution is perfect apart from the injected stalls and blocked cells, and faults are
  announced to the planner before it plans the step.
* The map is a synthetic generated layout, and benchmark instances use uniformly random
  starts and goals; results on other maps or task distributions will differ.
* CBS is the basic algorithm without the standard improvements (ICBS/cardinal conflicts,
  bypassing, symmetry reasoning, WDG heuristics), so it scales to fewer agents than
  state-of-the-art CBS variants.
* LaCAM is the original version (no LaCAM* anytime refinement, no swap technique), so
  its dense-instance success and solution quality are below published implementations.
* Lifelong control is PIBT only (no windowed replanning such as RHCR), and its liveness
  guarantee assumes a biconnected map; idle robots are not sent to parking spots.
* Benchmarks ran four instances in parallel on a laptop CPU under WSL2, so runtimes
  include some contention noise; each point has 10 instances (one-shot) or 3 seeds
  (lifelong).
* The service runs simulations synchronously inside the request (bounded to
  robots x steps <= 400k; `/solve` maps to 256 x 256 cells and 500 agents) and has no
  authentication.

## Docs

- [Design notes](docs/DESIGN_NOTES.md): pipeline, key equations, design choices and where each result comes from.
