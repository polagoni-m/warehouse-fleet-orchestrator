# Design notes

These notes summarise the pipeline, the formulas the code implements, the main design choices and where each
headline number comes from. The full result tables and the solver comparison are in the [README](../README.md).

## What it does

The repository plans and executes collision-free motion for a fleet of grid robots in a generated warehouse
(60 x 29 cells, 1100 of 1740 cells free). A C++17 core implements four multi-agent path finding (MAPF) solvers
(CBS, prioritized planning, PIBT and LaCAM) and a conflict checker, exposed to Python through pybind11. The Python
layer adds task allocation, a lifelong scheduler with a robot state machine, an execution monitor with fault
injection, a discrete-time simulator and a small FastAPI + SQLAlchemy service. Everything is a simulation: robots
occupy one cell, move to a 4-neighbour cell or wait in each time step, and there is no robot middleware, physics,
kinematics or localization error. Start and goal positions in the benchmarks are uniformly random.

## How it works

```mermaid
flowchart TD
    subgraph Py["Python layer (python/wfo)"]
        API[service/app.py<br/>FastAPI /solve /runs /warehouse]
        DB[service/db.py<br/>SQLAlchemy, SQLite or Postgres]
        SIM[sim.py<br/>tick loop]
        SCH[scheduler.py<br/>state machine, battery]
        ALC[allocation.py<br/>Hungarian / OR-Tools / greedy]
        MON[monitor.py<br/>faults, per-step re-check]
        LAY[layout.py<br/>BFS distance oracle]
        API --> DB
        API --> SIM
        SIM --> MON
        SIM --> SCH
        SCH --> ALC
        ALC --> LAY
    end
    subgraph Cpp["C++ core (cpp/src), via bindings.cpp"]
        GRID[grid.cpp<br/>grid, BFS, warehouse generator]
        CONF[conflicts.cpp<br/>vertex/swap/invalid/obstacle, SoC]
        AST[astar.cpp<br/>space-time A*]
        CBS[cbs.cpp<br/>CBS, prioritized planning]
        PIBT[pibt.cpp<br/>PIBT step]
        LAC[lacam.cpp<br/>LaCAM]
        CBS --> AST
        LAC --> PIBT
    end
    SIM -- "PIBT step per tick" --> PIBT
    MON -- "find_conflicts" --> CONF
    API -- "/solve" --> CBS
    API -- "/solve" --> LAC
    BENCH[benchmarks/one_shot.py<br/>benchmarks/lifelong.py] --> CSV[results/*_runs.csv]
    BENCH --> CBS
    BENCH --> SIM
    CSV --> REP[benchmarks/report.py] --> OUT[results/*_summary.md, *.png]
```

Stages:

1. **Map.** [`cpp/src/grid.cpp`](../cpp/src/grid.cpp) builds the 4-connected grid, runs BFS and generates the
   warehouse (shelf blocks, one-cell aisles, cross aisles, pack stations on the left wall, chargers on the bottom
   wall). [`python/wfo/layout.py`](../python/wfo/layout.py) wraps it and caches one BFS table per goal in
   `DistanceOracle`.
2. **Conflict model.** [`cpp/src/conflicts.cpp`](../cpp/src/conflicts.cpp) (`findConflicts`) reports vertex
   conflicts, swap (edge) conflicts, moves between non-adjacent cells and moves into obstacles; following and
   rotations are allowed. `sumOfCosts` and `makespanOf` score a joint plan.
3. **Low-level search.** [`cpp/src/astar.cpp`](../cpp/src/astar.cpp) (`spaceTimeAStar`) searches (cell, time)
   states under a `ConstraintTable`, with a `ConflictAvoidanceTable` as tie-breaker.
4. **One-shot solvers.** [`cpp/src/cbs.cpp`](../cpp/src/cbs.cpp) holds CBS and prioritized planning;
   [`cpp/src/pibt.cpp`](../cpp/src/pibt.cpp) holds PIBT and its one-shot driver;
   [`cpp/src/lacam.cpp`](../cpp/src/lacam.cpp) runs LaCAM over joint configurations with PIBT successors.
   [`cpp/src/bindings.cpp`](../cpp/src/bindings.cpp) exposes all of them as `_wfo_core` with the GIL released.
5. **Lifelong loop.** [`python/wfo/sim.py`](../python/wfo/sim.py) (`Simulation.step`) runs, per tick: fault
   injection and blocked-cell update in [`monitor.py`](../python/wfo/monitor.py), release of tasks held by
   long-stalled robots, task arrivals, the scheduler tick in [`scheduler.py`](../python/wfo/scheduler.py) (which
   calls [`allocation.py`](../python/wfo/allocation.py)), one PIBT step, the monitor's re-check of the executed
   joint move, and the position update.
6. **Service.** [`python/wfo/service/app.py`](../python/wfo/service/app.py) validates requests with Pydantic,
   runs a solve or a simulation synchronously and stores it through
   [`python/wfo/service/db.py`](../python/wfo/service/db.py).
7. **Benchmarks.** [`benchmarks/one_shot.py`](../benchmarks/one_shot.py) and
   [`benchmarks/lifelong.py`](../benchmarks/lifelong.py) write per-run CSVs;
   [`benchmarks/report.py`](../benchmarks/report.py) aggregates them into the summary tables and plots;
   [`benchmarks/machine.py`](../benchmarks/machine.py) records the machine description.

## Key equations

**Sum of costs and makespan** ([`cpp/src/conflicts.cpp`](../cpp/src/conflicts.cpp), `sumOfCosts`,
`makespanOf`). For agent $i$ with path $p_i$, let $T_i$ be the time it last arrives at its final cell (trailing
waits at the goal are free). Then

$$\mathrm{SoC} = \sum_{i=1}^{N} T_i, \qquad \mathrm{makespan} = \max_i T_i$$

**Lower bound used for solution quality** ([`benchmarks/one_shot.py`](../benchmarks/one_shot.py), `lb = sum(g.bfs(t)[s] ...)`).
With $d(s_i, g_i)$ the BFS shortest-path length on the static grid,

$$\mathrm{LB} = \sum_{i=1}^{N} d(s_i, g_i), \qquad \text{quality} = \frac{\mathrm{SoC}}{\mathrm{LB}} \ge 1$$

**Space-time A\* ordering** ([`cpp/src/astar.cpp`](../cpp/src/astar.cpp), `spaceTimeAStar`). A node is a cell
$u$ at time $t$; the open list is ordered by

$$f(u, t) = t + h(u), \qquad h(u) = d(u, g)$$

where $h$ is the exact BFS distance to the goal, so it is admissible and consistent. Ties in $f$ are broken by the
accumulated number of conflicts with other agents' current paths, $c \leftarrow c + \mathrm{CAT}(u, t)$.

**Allocation cost** ([`python/wfo/allocation.py`](../python/wfo/allocation.py), `cost_matrix`). For robot $r$ at
cell $x_r$ and task $k$ with pickup $a_k$, drop-off $b_k$ and release time $\tau_k$, at time $t$:

$$C_{rk} = d(x_r, a_k) + d(a_k, b_k) - \big\lfloor w \cdot \max(0, t - \tau_k) \big\rfloor$$

with ageing weight $w = 0.5$ (`SchedulerConfig.age_weight`). Unreachable pairs get a large constant `UNREACHABLE`.
The Hungarian allocator solves $\min_{\pi} \sum_r C_{r\pi(r)}$ with SciPy's `linear_sum_assignment`; the
`ortools` allocator solves the same problem as a cross-check.

**PIBT priority update** ([`cpp/src/pibt.cpp`](../cpp/src/pibt.cpp), `PIBT::step`). Each agent starts with a
distinct random fraction $\epsilon_i \in [0, 1)$. Every step,

$$\rho_i \leftarrow \begin{cases} \epsilon_i & \text{if agent } i \text{ is at its goal} \\ \rho_i + 1 & \text{otherwise} \end{cases}$$

and agents are processed in decreasing $\rho_i$, so an agent that has been away from its goal longer gets to move
first; the fraction keeps the order strict.

**Lifelong metrics** ([`python/wfo/sim.py`](../python/wfo/sim.py), `Simulation.run`). Over $S$ simulated steps
with $K$ completed tasks,

$$\text{throughput} = \frac{K}{S}, \qquad \text{latency}_k = t^{\text{done}}_k - \tau_k$$

The p95 latency is the element at index $\lfloor 0.95\,n \rfloor$ of the sorted latencies. The README's
"±" values are the population standard deviation over seeds (`statistics.pstdev` in
[`benchmarks/report.py`](../benchmarks/report.py)).

## Design choices

- **C++ core with a pybind11 boundary rather than pure Python.** The search loops (A*, CBS, PIBT, LaCAM) are where
  the time goes; the Python side only calls one solver or one PIBT step per tick, and the GIL is released during
  the call.
- **PIBT for lifelong control rather than replanning with CBS.** PIBT plans one step at a time, accepts goals that
  change between calls and stays under 1 ms per step for 200 robots in the committed runs, while plain CBS stops
  scaling at 30-40 agents on this map.
- **LaCAM alongside PIBT for one-shot instances.** One-shot PIBT livelocks when two agents must swap order in a
  one-cell aisle; LaCAM searches over joint configurations with PIBT as the successor generator and is complete,
  so it removes that failure mode at the cost of longer solutions at high density.
- **Optimal assignment (Hungarian) rather than only greedy.** Assignment is a small dense problem per round, so
  the optimum is cheap; greedy (oldest task, nearest free robot) is kept as the baseline it is compared against.
  The 64-task window bounds the matrix size, and the ageing bonus keeps old tasks from starving.
- **Exact BFS distances rather than Manhattan distance.** Shelves make Manhattan distance a poor estimate in this
  layout; `DistanceOracle` caches one BFS table per goal cell, which A*, the allocator and the monitor all reuse.
- **Independent re-validation of every plan.** The C++ conflict checker re-checks every solver output in the
  tests and the benchmark, and the monitor re-checks every executed simulation step, so "0 violations" is a
  measured count, not an assumption about the planner.
- **Brute-force references in the tests.** CBS optimality and LaCAM completeness are tested against an exhaustive
  joint-state search on small instances ([`cpp/tests/brute_force.hpp`](../cpp/tests/brute_force.hpp)), and the
  conflict checker against a naive reference on 500 random plans.
- **Synchronous service with request bounds.** `/runs` executes inside the request and is bounded
  (robots x steps <= 400k); this keeps the service simple and its results reproducible, at the cost of blocking
  on long runs.

## Limits and assumptions

- Grid-world simulation only: unit-time moves on a 4-connected grid, no acceleration, rotation time,
  localization error or communication delay. Execution is perfect apart from the injected stalls and blocked
  cells, and faults are announced to the planner before it plans the step.
- One synthetic generated layout and uniformly random starts, goals and pick points; other maps or task
  distributions will give different numbers.
- CBS is the basic algorithm (no cardinal-conflict prioritisation, bypassing, symmetry reasoning or WDG
  heuristics); LaCAM is the original version (no LaCAM\* refinement).
- Lifelong control is PIBT only (no windowed replanning); its liveness argument assumes a biconnected map, and
  idle robots are not sent to parking spots.
- Sample sizes are small: 10 instances per point for one-shot and 3 seeds for lifelong runs.
- CBS and LaCAM failures are 10 s timeouts, so their success rates near the limit depend on machine speed and
  load; benchmarks ran 4 worker processes in parallel on a laptop CPU under WSL2.
- The service has no authentication and runs simulations synchronously.

## Where the numbers come from

| Result | Producing script | Output file |
|---|---|---|
| One-shot success rate, median runtime, SoC / LB, makespan per solver and agent count | [`benchmarks/one_shot.py`](../benchmarks/one_shot.py) then [`benchmarks/report.py`](../benchmarks/report.py) | [`results/one_shot_runs.csv`](../results/one_shot_runs.csv), [`results/one_shot_summary.md`](../results/one_shot_summary.md), [`results/one_shot_summary.csv`](../results/one_shot_summary.csv) |
| SoC ratio to the CBS optimum at 40 agents: 1.137 (PP), 1.217 (PIBT), 1.240 (LaCAM) | same | [`results/one_shot_summary.md`](../results/one_shot_summary.md) |
| One-shot plot | [`benchmarks/report.py`](../benchmarks/report.py) | [`results/one_shot.png`](../results/one_shot.png) |
| Saturated throughput, e.g. 0.528 (Hungarian) vs 0.502 (greedy) tasks/step at 50 robots | [`benchmarks/lifelong.py`](../benchmarks/lifelong.py) then [`benchmarks/report.py`](../benchmarks/report.py) | [`results/lifelong_runs.csv`](../results/lifelong_runs.csv), [`results/lifelong_summary.md`](../results/lifelong_summary.md) |
| Throughput per robot 0.0125 (10 robots) to 0.0058 (200 robots), Hungarian | same | [`results/lifelong_summary.md`](../results/lifelong_summary.md) |
| Poisson arrivals at 0.5 tasks/step: throughput, mean and p95 latency | same | [`results/lifelong_summary.md`](../results/lifelong_summary.md), [`results/lifelong_summary.csv`](../results/lifelong_summary.csv) |
| Faults at 100 robots: 0.791 tasks/step, 0 violations, 1210 stalls, 272 blocks, 204 reassigned | same | [`results/lifelong_summary.md`](../results/lifelong_summary.md) |
| Lifelong plot | [`benchmarks/report.py`](../benchmarks/report.py) | [`results/lifelong_throughput.png`](../results/lifelong_throughput.png) |
| Machine, seeds, time limit, worker count | [`benchmarks/machine.py`](../benchmarks/machine.py) | [`results/machine_one_shot.json`](../results/machine_one_shot.json), [`results/machine_lifelong.json`](../results/machine_lifelong.json) |
| Test counts (29 GoogleTest cases, 2 ctest checks, 47 pytest cases) | [`scripts/ci_local.sh`](../scripts/ci_local.sh) | stated in the [README](../README.md); run locally and in [CI](../.github/workflows/ci.yml) |
