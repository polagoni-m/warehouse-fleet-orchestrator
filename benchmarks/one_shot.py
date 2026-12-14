"""One-shot MAPF benchmark on the generated 60x29 warehouse.

For every agent count, `--instances` random instances (distinct random starts
and goals among free cells, seeded) are solved by CBS, prioritized planning
(PP), PIBT and LaCAM. Every reported solution is re-validated with the
conflict checker. Once an algorithm solves 0 % of the instances at some agent
count, larger counts are skipped for it (recorded as "skipped").

    PYTHONPATH=python python benchmarks/one_shot.py --out results
"""

from __future__ import annotations

import argparse
import csv
import random
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from machine import write as write_machine

AGENTS = [5, 10, 20, 30, 40, 50, 60, 80, 100, 150, 200]
ALGOS = ["cbs", "pp", "pibt", "lacam"]
FIELDS = [
    "algo",
    "agents",
    "instance",
    "status",
    "success",
    "soc",
    "makespan",
    "lower_bound",
    "runtime_ms",
    "high_level",
    "low_level",
    "conflicts",
]


def make_instance(cells: list[int], agents: int, instance: int) -> tuple[list[int], list[int]]:
    rng = random.Random(100_003 * agents + instance)
    return rng.sample(cells, agents), rng.sample(cells, agents)


def solve(job: tuple[str, int, int, float, int]) -> dict:
    from wfo import core

    algo, agents, instance, limit, max_steps = job
    wh = core.make_warehouse(core.WarehouseParams())
    g = wh.grid
    starts, goals = make_instance(g.free_cells(), agents, instance)
    if algo == "cbs":
        r = core.cbs(g, starts, goals, limit)
    elif algo == "pp":
        r = core.prioritized(g, starts, goals, limit, instance)
    elif algo == "pibt":
        r = core.pibt_solve(g, starts, goals, max_steps, instance)
    else:
        r = core.lacam(g, starts, goals, limit, instance)
    conflicts = -1
    if r.success:
        conflicts = len(core.find_conflicts(g, r.paths))
        ends_ok = [p[0] for p in r.paths] == starts and [p[-1] for p in r.paths] == goals
        if not ends_ok:
            conflicts += 1000
    lb = sum(g.bfs(t)[s] for s, t in zip(starts, goals, strict=True))
    return {
        "algo": algo,
        "agents": agents,
        "instance": instance,
        "status": r.status,
        "success": int(r.success),
        "soc": r.soc if r.success else "",
        "makespan": r.makespan if r.success else "",
        "lower_bound": lb,
        "runtime_ms": round(r.runtime_ms, 3),
        "high_level": r.high_level_expanded,
        "low_level": r.low_level_expanded,
        "conflicts": conflicts if r.success else "",
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path("results"))
    ap.add_argument("--instances", type=int, default=10)
    ap.add_argument("--time-limit", type=float, default=10.0)
    ap.add_argument("--max-steps", type=int, default=3000)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--agents", type=int, nargs="*", default=AGENTS)
    ap.add_argument("--algos", nargs="*", default=ALGOS)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    rows: list[dict] = []
    t0 = time.time()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        dead: set[str] = set()
        for n in args.agents:
            jobs = [
                (a, n, i, args.time_limit, args.max_steps)
                for a in args.algos
                if a not in dead
                for i in range(args.instances)
            ]
            res = list(pool.map(solve, jobs))
            rows.extend(res)
            for a in args.algos:
                if a in dead:
                    rows.extend(
                        {**dict.fromkeys(FIELDS, ""), "algo": a, "agents": n, "instance": i, "status": "skipped"}
                        for i in range(args.instances)
                    )
                    continue
                got = [r for r in res if r["algo"] == a]
                rate = sum(r["success"] for r in got) / len(got)
                if rate == 0:
                    dead.add(a)
                print(f"agents={n:4d} {a:6s} success={rate:.2f} ({time.time() - t0:.0f}s)", flush=True)
    with open(args.out / "one_shot_runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    write_machine(
        args.out / "machine_one_shot.json",
        args.workers,
        {
            "benchmark": "one_shot",
            "map": "generated warehouse 60x29 (default WarehouseParams), 1100 free cells",
            "instances_per_point": args.instances,
            "time_limit_s": args.time_limit,
            "pibt_max_steps": args.max_steps,
            "seed_rule": "random.Random(100003 * agents + instance); PP/PIBT/LaCAM seed = instance",
            "wall_s": round(time.time() - t0, 1),
        },
    )


if __name__ == "__main__":
    main()
