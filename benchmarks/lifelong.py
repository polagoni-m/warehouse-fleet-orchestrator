"""Lifelong (continuous task) benchmark: throughput of the PIBT-based fleet.

Scenarios (all seeded, 2000 steps unless overridden):

* ``saturated``: the task queue is kept at 2x the fleet size, so throughput
  measures what the fleet can deliver; Hungarian vs greedy allocation.
* ``poisson``: tasks arrive at 0.5 per step; latency comparison of the
  allocators at a load the fleet can sustain.
* ``faults``: saturated queue with robot stalls and temporarily blocked aisle
  cells injected by the execution monitor.

    PYTHONPATH=python python benchmarks/lifelong.py --out results
"""

from __future__ import annotations

import argparse
import csv
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from machine import write as write_machine

ROBOTS = [10, 25, 50, 75, 100, 150, 200]
FIELDS = [
    "scenario",
    "allocator",
    "robots",
    "seed",
    "steps",
    "completed",
    "throughput",
    "mean_latency",
    "p95_latency",
    "violations",
    "stall_events",
    "block_events",
    "reassignments",
    "mean_plan_ms",
    "wall_s",
]


def run_one(job: tuple[str, str, int, int, int]) -> dict:
    from wfo.sim import SimConfig, run

    scenario, allocator, robots, seed, steps = job
    kw = {"robots": robots, "steps": steps, "seed": seed, "allocator": allocator}
    if scenario == "saturated":
        kw["backlog"] = 2 * robots
    elif scenario == "poisson":
        kw["arrival_rate"] = 0.5
    elif scenario == "faults":
        kw.update(backlog=2 * robots, stall_prob=0.002, block_prob=0.05)
    r = run(SimConfig(**kw))
    return {
        "scenario": scenario,
        "allocator": allocator,
        "robots": robots,
        "seed": seed,
        "steps": steps,
        "completed": r.completed,
        "throughput": round(r.throughput, 4),
        "mean_latency": round(r.mean_latency, 2) if r.mean_latency is not None else "",
        "p95_latency": r.p95_latency if r.p95_latency is not None else "",
        "violations": r.violations,
        "stall_events": r.stall_events,
        "block_events": r.block_events,
        "reassignments": r.reassignments,
        "mean_plan_ms": round(r.mean_plan_ms, 4),
        "wall_s": round(r.wall_s, 2),
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path("results"))
    ap.add_argument("--steps", type=int, default=2000)
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--workers", type=int, default=4)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    jobs = []
    for seed in range(args.seeds):
        for n in ROBOTS:
            for alloc in ("hungarian", "greedy"):
                jobs.append(("saturated", alloc, n, seed, args.steps))
        for n in (25, 50, 100):
            for alloc in ("hungarian", "greedy"):
                jobs.append(("poisson", alloc, n, seed, args.steps))
        for n in (50, 100, 150):
            jobs.append(("faults", "hungarian", n, seed, args.steps))
    t0 = time.time()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(run_one, jobs))
    with open(args.out / "lifelong_runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    write_machine(
        args.out / "machine_lifelong.json",
        args.workers,
        {
            "benchmark": "lifelong",
            "steps": args.steps,
            "seeds": list(range(args.seeds)),
            "service_time_steps": 2,
            "faults": "stall_prob=0.002 per robot-step (5-20 steps), block_prob=0.05 per step (20-60 steps, max 5)",
            "wall_s": round(time.time() - t0, 1),
        },
    )
    print(f"{len(rows)} runs in {time.time() - t0:.0f}s")


if __name__ == "__main__":
    main()
