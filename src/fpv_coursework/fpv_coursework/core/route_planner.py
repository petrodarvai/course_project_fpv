"""Route planning service: map -> inflated grid -> search -> processed path.

``RoutePlanner`` glues together the map, the selected search algorithm and
path post-processing and computes the indicators of table 7 for every plan.
It knows nothing about ROS; the planner node only converts messages.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import List, Optional, Sequence

import numpy as np

from .geometry import Point2D, count_turns, distance, path_length
from .grid_map import CostGrid, GridMap
from .path_processing import (
    cells_to_points,
    count_transitions,
    make_line_of_sight,
    path_is_clear,
    remove_collinear,
    sample_segment,
    segment_hits_occupied,
    smooth,
)
from .planning.graph_search import GraphSearchPlanner


@dataclass
class RoutePlan:
    """A planned path with the indicators used in the experiments."""

    success: bool
    reason: str = ""
    points: List[Point2D] = field(default_factory=list)
    raw_points: List[Point2D] = field(default_factory=list)
    length: float = 0.0
    raw_length: float = 0.0
    planning_time_ms: float = 0.0
    search_time_ms: float = 0.0
    expanded_cells: int = 0
    orthogonal_steps: int = 0
    diagonal_steps: int = 0
    turns: int = 0
    smoothing_iterations: int = 0
    min_clearance: float = math.inf
    start_escaped: bool = False

    def summary(self) -> dict:
        return {
            "success": self.success,
            "reason": self.reason,
            "length_m": round(self.length, 3),
            "raw_length_m": round(self.raw_length, 3),
            "planning_time_ms": round(self.planning_time_ms, 2),
            "search_time_ms": round(self.search_time_ms, 2),
            "expanded_cells": self.expanded_cells,
            "orthogonal_steps": self.orthogonal_steps,
            "diagonal_steps": self.diagonal_steps,
            "turns": self.turns,
            "smoothing_iterations": self.smoothing_iterations,
            "min_clearance_m": None if math.isinf(self.min_clearance) else round(self.min_clearance, 3),
            "start_escaped": self.start_escaped,
            "points": [[round(p.x, 3), round(p.y, 3)] for p in self.points],
            "raw_points": [[round(p.x, 3), round(p.y, 3)] for p in self.raw_points],
        }


class RoutePlanner:
    """Plans a safe path between two world points on an occupancy grid."""

    def __init__(
        self,
        search: GraphSearchPlanner,
        safety_margin: float,
        smoothing_mode: str = "until_converged",
        unknown_cost: float = 2.0,
        escape_radius: float = 1.0,
    ) -> None:
        self.search = search
        self.safety_margin = safety_margin
        self.smoothing_mode = smoothing_mode
        self.unknown_cost = unknown_cost
        self.escape_radius = escape_radius

    def cost_grid(self, grid: GridMap) -> CostGrid:
        return CostGrid.from_map(grid, self.safety_margin, self.unknown_cost)

    def plan(
        self,
        grid: GridMap,
        start: Point2D,
        goal: Point2D,
        cost_grid: Optional[CostGrid] = None,
    ) -> RoutePlan:
        started = time.perf_counter()
        costs = cost_grid if cost_grid is not None else self.cost_grid(grid)
        plan = self._plan(costs, start, goal)
        plan.planning_time_ms = (time.perf_counter() - started) * 1000.0
        return plan

    def _plan(self, costs: CostGrid, start: Point2D, goal: Point2D) -> RoutePlan:
        grid = costs.grid
        start_cell = grid.world_to_cell(start)
        goal_cell = grid.world_to_cell(goal)
        if not grid.in_bounds(start_cell):
            return RoutePlan(False, reason="start_outside_map")
        if not grid.in_bounds(goal_cell):
            return RoutePlan(False, reason="goal_outside_map")
        if not costs.is_traversable(goal_cell):
            return RoutePlan(False, reason="goal_blocked")

        # The drone may already be inside the inflated zone, e.g. when it
        # stopped in front of an obstacle that LiDAR is still mapping. Then
        # the route starts with a short exit segment to the nearest free cell
        # (at most escape_radius long, not crossing the obstacle itself), and
        # the search, smoothing and validation start from that free cell.
        exit_point: Optional[Point2D] = None
        if not costs.is_traversable(start_cell):
            radius_cells = int(math.ceil(self.escape_radius / grid.resolution))
            free_cell = costs.nearest_traversable(start_cell, radius_cells)
            if free_cell is None:
                return RoutePlan(False, reason="start_blocked")
            exit_point = grid.cell_to_world(free_cell)
            if segment_hits_occupied(grid, start, exit_point):
                return RoutePlan(False, reason="start_blocked")
            start_cell = free_cell

        result = self.search.search(costs, start_cell, goal_cell)
        if not result.success:
            return RoutePlan(
                False,
                reason=result.reason,
                expanded_cells=result.expanded,
                search_time_ms=result.time_ms,
            )

        search_start = exit_point if exit_point is not None else start
        raw_points = cells_to_points(result.cells, costs, search_start, goal)
        orthogonal, diagonal = count_transitions(result.cells)
        line_of_sight = make_line_of_sight(costs)
        shortened = remove_collinear(raw_points)
        smoothed = smooth(shortened, line_of_sight, self.smoothing_mode)

        if not path_is_clear(smoothed.points, line_of_sight):
            return RoutePlan(False, reason="path_validation_failed")

        points = list(smoothed.points)
        if exit_point is not None:
            points.insert(0, start)
            raw_points.insert(0, start)
        escaped = exit_point is not None

        return RoutePlan(
            True,
            reason="ok",
            points=points,
            raw_points=raw_points,
            length=path_length(points),
            raw_length=path_length(raw_points),
            search_time_ms=result.time_ms,
            expanded_cells=result.expanded,
            orthogonal_steps=orthogonal,
            diagonal_steps=diagonal,
            turns=count_turns(points),
            smoothing_iterations=smoothed.iterations,
            min_clearance=path_clearance(costs.grid, points),
            start_escaped=escaped,
        )

    def is_blocked(
        self, costs: CostGrid, position: Point2D, remaining: Sequence[Point2D]
    ) -> bool:
        """True when the rest of the current path crosses an inflated
        obstacle (used to detect a new obstacle on the route, FR-9)."""
        if not remaining:
            return False
        line_of_sight = make_line_of_sight(costs)
        # The drone itself may be inside the zone (it is leaving it along the
        # exit segment): blocked samples are tolerated only at the beginning of
        # the current segment and only within escape_radius of the drone.
        step = costs.grid.resolution * 0.25
        leaving = True
        for point in sample_segment(position, remaining[0], step):
            if costs.is_point_traversable(point):
                leaving = False
            elif not leaving or distance(point, position) > self.escape_radius:
                return True
        return not path_is_clear(list(remaining), line_of_sight)


def path_clearance(grid: GridMap, points: Sequence[Point2D], step: float = 0.05) -> float:
    """Minimum distance between a polyline and occupied cells, metres."""
    rows, cols = np.nonzero(grid.occupied_mask())
    if rows.size == 0 or not points:
        return math.inf
    xs = grid.origin_x + (cols + 0.5) * grid.resolution
    ys = grid.origin_y + (rows + 0.5) * grid.resolution
    samples_x: List[float] = []
    samples_y: List[float] = []
    for a, b in zip(points, points[1:]):
        count = max(1, int(math.ceil(math.hypot(b.x - a.x, b.y - a.y) / step)))
        for i in range(count):
            t = i / count
            samples_x.append(a.x + (b.x - a.x) * t)
            samples_y.append(a.y + (b.y - a.y) * t)
    samples_x.append(points[-1].x)
    samples_y.append(points[-1].y)
    best = math.inf
    for sx, sy in zip(samples_x, samples_y):
        best = min(best, float(np.min(np.hypot(xs - sx, ys - sy))))
    return max(0.0, best - grid.resolution / 2.0)
