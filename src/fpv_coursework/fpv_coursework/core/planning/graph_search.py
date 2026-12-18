"""Best-first graph search on a grid: f(n) = g(n) + w * h(n), formula (7).

One implementation covers every algorithm of appendix C:

* A*            - w = 1, Manhattan (4 neighbours) or diagonal (8 neighbours);
* Weighted A*   - w > 1;
* Dijkstra      - h(n) = 0 (w = 0), 8 neighbours (variant 7).

The planner only needs ``height``, ``width``, ``flat_traversable()`` and
``flat_cost_factor()`` from the grid, so the algorithm can be swapped without
touching the mission or path-following code (NFR-8).
"""
from __future__ import annotations

import heapq
import itertools
import math
import time
from dataclasses import dataclass, field
from typing import List, Protocol, Sequence

from .heuristics import Heuristic, zero
from .neighborhood import moves_for

Cell = tuple


class PlanningGrid(Protocol):
    height: int
    width: int

    def flat_traversable(self) -> List[bool]: ...

    def flat_cost_factor(self) -> List[float]: ...


@dataclass
class SearchResult:
    """Outcome of one search."""

    success: bool
    cells: List[Cell] = field(default_factory=list)
    cost: float = math.inf
    expanded: int = 0
    time_ms: float = 0.0
    reason: str = ""


class GraphSearchPlanner:
    """Generic grid best-first search."""

    def __init__(
        self,
        name: str,
        connectivity: int,
        heuristic: Heuristic = zero,
        weight: float = 1.0,
    ) -> None:
        if weight < 0.0:
            raise ValueError("Heuristic weight must not be negative")
        self.name = name
        self.connectivity = connectivity
        self.heuristic = heuristic
        self.weight = weight
        self.moves = moves_for(connectivity)

    def describe(self) -> str:
        return (
            f"{self.name} (neighbours={self.connectivity}, "
            f"heuristic={self.heuristic.__name__}, w={self.weight})"
        )

    def search(self, grid: PlanningGrid, start: Cell, goal: Cell) -> SearchResult:
        started = time.perf_counter()
        result = self._search(grid, start, goal)
        result.time_ms = (time.perf_counter() - started) * 1000.0
        return result

    def _search(self, grid: PlanningGrid, start: Cell, goal: Cell) -> SearchResult:
        height, width = grid.height, grid.width

        def inside(cell: Sequence[int]) -> bool:
            return 0 <= cell[0] < height and 0 <= cell[1] < width

        if not inside(start):
            return SearchResult(False, reason="start_outside_map")
        if not inside(goal):
            return SearchResult(False, reason="goal_outside_map")

        traversable = grid.flat_traversable()
        cost_factor = grid.flat_cost_factor()
        start_index = start[0] * width + start[1]
        goal_index = goal[0] * width + goal[1]
        if not traversable[start_index]:
            return SearchResult(False, reason="start_blocked")
        if not traversable[goal_index]:
            return SearchResult(False, reason="goal_blocked")

        heuristic = self.heuristic
        weight = self.weight
        goal_row, goal_col = goal
        use_heuristic = weight > 0.0 and heuristic is not zero

        g_score = {start_index: 0.0}
        parent = {start_index: -1}
        closed = bytearray(height * width)
        counter = itertools.count()
        h0 = weight * heuristic(start[0], start[1], goal_row, goal_col) if use_heuristic else 0.0
        open_heap = [(h0, next(counter), start_index)]
        expanded = 0

        while open_heap:
            _, _, index = heapq.heappop(open_heap)
            if closed[index]:
                continue
            closed[index] = 1
            expanded += 1
            if index == goal_index:
                return SearchResult(
                    True,
                    cells=self._reconstruct(parent, index, width),
                    cost=g_score[index],
                    expanded=expanded,
                )
            row, col = divmod(index, width)
            g_current = g_score[index]
            for d_row, d_col, step in self.moves:
                n_row, n_col = row + d_row, col + d_col
                if not (0 <= n_row < height and 0 <= n_col < width):
                    continue
                n_index = n_row * width + n_col
                if closed[n_index] or not traversable[n_index]:
                    continue
                if d_row != 0 and d_col != 0:
                    # No corner cutting: both orthogonal cells must be free.
                    if not traversable[row * width + n_col]:
                        continue
                    if not traversable[n_row * width + col]:
                        continue
                tentative = g_current + step * cost_factor[n_index]
                if tentative < g_score.get(n_index, math.inf):
                    g_score[n_index] = tentative
                    parent[n_index] = index
                    priority = tentative
                    if use_heuristic:
                        priority += weight * heuristic(n_row, n_col, goal_row, goal_col)
                    heapq.heappush(open_heap, (priority, next(counter), n_index))

        return SearchResult(False, expanded=expanded, reason="no_path")

    @staticmethod
    def _reconstruct(parent: dict, index: int, width: int) -> List[Cell]:
        cells: List[Cell] = []
        while index != -1:
            cells.append(divmod(index, width))
            index = parent[index]
        cells.reverse()
        return cells
