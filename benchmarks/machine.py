"""Record the machine, compiler and library versions next to the results."""

from __future__ import annotations

import json
import os
import platform
import subprocess
import sys
from datetime import UTC, datetime
from pathlib import Path


def _cmd(args: list[str]) -> str:
    try:
        return subprocess.run(args, capture_output=True, text=True, check=False).stdout.strip()
    except OSError:
        return ""


def cpu_model() -> str:
    try:
        for line in Path("/proc/cpuinfo").read_text().splitlines():
            if line.startswith("model name"):
                return line.split(":", 1)[1].strip()
    except OSError:
        pass
    return platform.processor() or "unknown"


def machine_info(workers: int) -> dict:
    import numpy
    import ortools
    import scipy

    return {
        "date_utc": datetime.now(UTC).isoformat(timespec="seconds"),
        "cpu": cpu_model(),
        "logical_cpus": os.cpu_count(),
        "benchmark_workers": workers,
        "os": platform.platform(),
        "kernel": platform.release(),
        "python": sys.version.split()[0],
        "compiler": _cmd(["c++", "--version"]).splitlines()[0] if _cmd(["c++", "--version"]) else "unknown",
        "build_type": "Release (-O3 via CMake default flags)",
        "numpy": numpy.__version__,
        "scipy": scipy.__version__,
        "ortools": ortools.__version__,
    }


def write(path: Path, workers: int, extra: dict | None = None) -> None:
    info = machine_info(workers)
    if extra:
        info.update(extra)
    path.write_text(json.dumps(info, indent=2) + "\n")
