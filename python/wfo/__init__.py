"""warehouse-fleet-orchestrator: multi-robot path planning and fleet orchestration
for a grid-world warehouse simulation.

The MAPF solvers (CBS, prioritized planning, PIBT, LaCAM) and the conflict
checker live in the C++ extension module ``wfo._wfo_core``; this package adds
task allocation, a lifelong scheduler, an execution monitor, a simulator and a
small FastAPI service on top.
"""

from wfo import _wfo_core as core

__all__ = ["core", "__version__"]
__version__ = "0.1.0"
