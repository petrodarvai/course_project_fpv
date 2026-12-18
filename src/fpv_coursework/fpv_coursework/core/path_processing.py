"""Path post-processing (section 8.3 of the guidelines).

The follower must not visit every grid cell, so the raw search result is
first shortened by removing points lying on one straight line and then
smoothed by removing vertices whose neighbours see each other without
crossing an inflated obstacle. Smoothing modes are the values studied in the
experiments of table 6: ``none``, ``single`` (one iteration) and
``until_converged`` (repeat until nothing changes; the base mode).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, List, Sequence, Tuple

from .geometry import Point2D, distance
from .grid_map import Cell, CostGrid, GridMap

SMOOTHING_MODES = ("none", "single", "until_converged")

LineOfSight = Callable[[Point2D, Point2D], bool]


@dataclass
class SmoothingResult:
    points: List[Point2D]
    iterations: int


def count_transitions(cells: Sequence[Cell]) -> Tuple[int, int]:
    """Number of (horizontal/vertical, diagonal) steps in a grid path."""
    orthogonal = diagonal = 0
    for (r0, c0), (r1, c1) in zip(cells, cells[1:]):
        if r0 != r1 and c0 != c1:
            diagonal += 1
        else:
            orthogonal += 1
    return orthogonal, diagonal


def cells_to_points(
    cells: Sequence[Cell], cost_grid: CostGrid, start: Point2D, goal: Point2D
) -> List[Point2D]:
    """Cell centres as world points; the ends are replaced by the exact
    start position of the drone and the exact waypoint."""
    points = [cost_grid.grid.cell_to_world(cell) for cell in cells]
    if not points:
        return []
    if len(points) == 1:
        return [start, goal]
    points[0] = start
    points[-1] = goal
    return points


def remove_collinear(points: Sequence[Point2D], tolerance: float = 1e-6) -> List[Point2D]:
    """Drop intermediate points that lie on the line of their neighbours."""
    if len(points) <= 2:
        return list(points)
    result = [points[0]]
    for i in range(1, len(points) - 1):
        a, b, c = result[-1], points[i], points[i + 1]
        cross = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x)
        if abs(cross) > tolerance:
            result.append(b)
    result.append(points[-1])
    return result


def make_line_of_sight(cost_grid: CostGrid, step_fraction: float = 0.25) -> LineOfSight:
    """Collision check of a straight segment against the inflated grid.

    The segment is sampled every ``step_fraction`` of a cell and every sample
    must lie in a traversable cell, so a shortcut can never cut through the
    safety margin. Leaving the inflated zone when the drone is already inside
    it is handled by the route planner as a separate exit segment.
    """
    step = cost_grid.grid.resolution * step_fraction

    def line_of_sight(a: Point2D, b: Point2D) -> bool:
        return all(cost_grid.is_point_traversable(p) for p in sample_segment(a, b, step))

    return line_of_sight


def sample_segment(a: Point2D, b: Point2D, step: float) -> List[Point2D]:
    """Points along segment a-b, ends included, not farther apart than step."""
    samples = max(1, int(math.ceil(distance(a, b) / step)))
    return [Point2D(a.x + (b.x - a.x) * i / samples, a.y + (b.y - a.y) * i / samples)
            for i in range(samples + 1)]


def segment_hits_occupied(grid: GridMap, a: Point2D, b: Point2D) -> bool:
    """True when segment a-b crosses an occupied cell of the map itself (not
    of the inflated zone): used for the exit segment out of the margin."""
    for point in sample_segment(a, b, grid.resolution * 0.25):
        cell = grid.world_to_cell(point)
        if grid.in_bounds(cell) and grid.is_occupied(cell):
            return True
    return False


def smoothing_pass(points: Sequence[Point2D], line_of_sight: LineOfSight) -> List[Point2D]:
    """One smoothing iteration: walk along the path and drop every vertex
    whose previous kept vertex sees the following vertex directly."""
    if len(points) <= 2:
        return list(points)
    result = [points[0]]
    for i in range(1, len(points) - 1):
        if not line_of_sight(result[-1], points[i + 1]):
            result.append(points[i])
    result.append(points[-1])
    return result


def smooth(points: Sequence[Point2D], line_of_sight: LineOfSight, mode: str) -> SmoothingResult:
    """Apply the smoothing mode; returns the path and the iteration count."""
    if mode not in SMOOTHING_MODES:
        raise ValueError(f"Unknown smoothing mode '{mode}', expected {SMOOTHING_MODES}")
    current = list(points)
    if mode == "none":
        return SmoothingResult(current, 0)
    max_iterations = 1 if mode == "single" else 100
    iterations = 0
    while iterations < max_iterations:
        iterations += 1
        updated = smoothing_pass(current, line_of_sight)
        changed = updated != current
        current = updated
        if not changed:
            break
    return SmoothingResult(current, iterations)


def path_is_clear(points: Sequence[Point2D], line_of_sight: LineOfSight) -> bool:
    """True when every segment of the path is collision free."""
    return all(line_of_sight(a, b) for a, b in zip(points, points[1:]))
