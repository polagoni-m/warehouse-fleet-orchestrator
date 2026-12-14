"""Warehouse layout helpers on top of the C++ grid."""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache

from wfo import core


@dataclass(frozen=True)
class LayoutSpec:
    """Parameters of the generated warehouse (see ``core.WarehouseParams``)."""

    shelf_blocks_x: int = 8
    shelf_blocks_y: int = 8
    shelf_length: int = 5
    aisle_width: int = 1
    cross_aisle: int = 2
    margin: int = 3

    def params(self) -> core.WarehouseParams:
        p = core.WarehouseParams()
        p.shelf_blocks_x = self.shelf_blocks_x
        p.shelf_blocks_y = self.shelf_blocks_y
        p.shelf_length = self.shelf_length
        p.aisle_width = self.aisle_width
        p.cross_aisle = self.cross_aisle
        p.margin = self.margin
        return p


@lru_cache(maxsize=16)
def make_warehouse(spec: LayoutSpec = LayoutSpec()) -> core.Warehouse:
    """Generate (and cache) a warehouse for ``spec``."""
    return core.make_warehouse(spec.params())


class DistanceOracle:
    """Caches single-source BFS tables so that d(u, v) is O(1) after warm-up."""

    def __init__(self, grid: core.Grid) -> None:
        self.grid = grid
        self._tables: dict[int, list[int]] = {}

    def table(self, goal: int) -> list[int]:
        t = self._tables.get(goal)
        if t is None:
            t = self.grid.bfs(goal)
            self._tables[goal] = t
        return t

    def __call__(self, u: int, v: int) -> int:
        return self.table(v)[u]
