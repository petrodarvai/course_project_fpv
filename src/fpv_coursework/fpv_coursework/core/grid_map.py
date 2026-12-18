"""Occupancy grid representation (section 8.1 of the guidelines).

A ``GridMap`` mirrors ``nav_msgs/msg/OccupancyGrid``: cell size, width,
height, origin and a row-major array of values where 0 is free, 100 is
occupied and -1 is unknown. ``CostGrid`` is the planning view of the map:
occupied cells inflated by the safety margin plus the cost of unknown cells.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

from .geometry import Point2D

Cell = Tuple[int, int]  # (row, col)

UNKNOWN = -1
FREE = 0
OCCUPIED = 100


class GridMap:
    """Occupancy grid with metre <-> cell conversions."""

    def __init__(
        self,
        width: int,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
        data: Sequence[int],
        occupied_threshold: int = 50,
    ) -> None:
        if width <= 0 or height <= 0:
            raise ValueError("Map width and height must be positive")
        if resolution <= 0.0:
            raise ValueError("Map resolution must be positive")
        values = np.asarray(data, dtype=np.int16)
        if values.size != width * height:
            raise ValueError(
                f"Map data has {values.size} cells, expected {width * height}"
            )
        self.width = int(width)
        self.height = int(height)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.occupied_threshold = int(occupied_threshold)
        self.values = values.reshape((self.height, self.width))

    # ------------------------------------------------------------------ #
    # Conversions, formulas (5) and (6)
    # ------------------------------------------------------------------ #
    def world_to_cell(self, point: Point2D) -> Cell:
        """col = floor((x - origin_x) / resolution),
        row = floor((y - origin_y) / resolution)."""
        col = math.floor((point.x - self.origin_x) / self.resolution)
        row = math.floor((point.y - self.origin_y) / self.resolution)
        return (row, col)

    def cell_to_world(self, cell: Cell) -> Point2D:
        """Centre of a cell in world coordinates (inverse of the above)."""
        row, col = cell
        return Point2D(
            self.origin_x + (col + 0.5) * self.resolution,
            self.origin_y + (row + 0.5) * self.resolution,
        )

    def in_bounds(self, cell: Cell) -> bool:
        row, col = cell
        return 0 <= row < self.height and 0 <= col < self.width

    # ------------------------------------------------------------------ #
    # Cell classification
    # ------------------------------------------------------------------ #
    def occupied_mask(self) -> np.ndarray:
        return self.values >= self.occupied_threshold

    def unknown_mask(self) -> np.ndarray:
        return self.values < 0

    def is_occupied(self, cell: Cell) -> bool:
        return self.in_bounds(cell) and bool(
            self.values[cell[0], cell[1]] >= self.occupied_threshold
        )

    def with_points_occupied(self, points: Iterable[Point2D]) -> "GridMap":
        """Copy of the map with the given world points marked occupied.

        Used to overlay fresh LiDAR hits on top of the SLAM map so that a new
        obstacle is seen before SLAM integrates it. Points outside the map
        are ignored.
        """
        copy = GridMap(
            self.width,
            self.height,
            self.resolution,
            self.origin_x,
            self.origin_y,
            self.values.ravel().copy(),
            self.occupied_threshold,
        )
        for point in points:
            cell = copy.world_to_cell(point)
            if copy.in_bounds(cell):
                copy.values[cell[0], cell[1]] = OCCUPIED
        return copy

    def distance_to_nearest_occupied(self, point: Point2D) -> float:
        """Distance from a point to the closest occupied cell surface, m."""
        rows, cols = np.nonzero(self.occupied_mask())
        if rows.size == 0:
            return math.inf
        xs = self.origin_x + (cols + 0.5) * self.resolution
        ys = self.origin_y + (rows + 0.5) * self.resolution
        centre_distance = float(np.min(np.hypot(xs - point.x, ys - point.y)))
        return max(0.0, centre_distance - self.resolution / 2.0)


def dilate(mask: np.ndarray, radius_cells: float) -> np.ndarray:
    """Binary dilation of ``mask`` with a disk of the given radius in cells.

    A cell becomes set when the distance between its centre and the centre of
    any set cell is strictly smaller than ``radius_cells``.
    """
    result = mask.copy()
    if radius_cells <= 0.0:
        return result
    height, width = mask.shape
    reach = int(math.ceil(radius_cells))
    limit = radius_cells * radius_cells
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            if (dr == 0 and dc == 0) or dr * dr + dc * dc >= limit:
                continue
            if abs(dr) >= height or abs(dc) >= width:
                continue
            target = result[
                max(0, dr): height + min(0, dr),
                max(0, dc): width + min(0, dc),
            ]
            source = mask[
                max(0, -dr): height + min(0, -dr),
                max(0, -dc): width + min(0, -dc),
            ]
            np.logical_or(target, source, out=target)
    return result


@dataclass
class CostGrid:
    """Planning view of a map: blocked cells and per-cell step cost factor."""

    grid: GridMap
    safety_margin: float
    blocked: np.ndarray
    unknown: np.ndarray
    unknown_cost: float

    @classmethod
    def from_map(
        cls,
        grid: GridMap,
        safety_margin: float,
        unknown_cost: float = 2.0,
    ) -> "CostGrid":
        """Inflate occupied cells by the safety margin.

        The occupied cell stands for an obstacle surface up to half a cell
        away from its centre, so a cell is kept free only if its centre is at
        least ``safety_margin + resolution / 2`` from every occupied centre.
        This guarantees the planned clearance is not below the margin.
        """
        if safety_margin < 0.0:
            raise ValueError("Safety margin must not be negative")
        if unknown_cost < 1.0:
            raise ValueError("Unknown cell cost must be >= 1")
        radius_cells = (safety_margin + grid.resolution / 2.0) / grid.resolution
        blocked = dilate(grid.occupied_mask(), radius_cells)
        return cls(grid, safety_margin, blocked, grid.unknown_mask(), unknown_cost)

    @property
    def height(self) -> int:
        return self.grid.height

    @property
    def width(self) -> int:
        return self.grid.width

    @property
    def radius_cells(self) -> float:
        return (self.safety_margin + self.grid.resolution / 2.0) / self.grid.resolution

    def with_obstacle_points(
        self, points: Iterable[Point2D], ignore_near_occupied: float = 0.0
    ) -> "CostGrid":
        """Add point obstacles (fresh LiDAR hits) without re-inflating the
        whole map: only a disk around every new occupied cell is blocked.

        Hits closer than ``ignore_near_occupied`` metres to an already
        occupied cell are treated as noise of a known wall and skipped."""
        overlay = self.grid.with_points_occupied(points)
        known = self.grid.occupied_mask()
        if ignore_near_occupied > 0.0:
            known = dilate(known, ignore_near_occupied / self.grid.resolution + 0.5)
            overlay.values[(overlay.values >= overlay.occupied_threshold) & known
                           & ~self.grid.occupied_mask()] = FREE
        new_cells = np.argwhere(overlay.occupied_mask() & ~known)
        blocked = self.blocked.copy()
        if new_cells.size:
            radius = self.radius_cells
            reach = int(math.ceil(radius))
            offsets = np.array(
                [
                    (dr, dc)
                    for dr in range(-reach, reach + 1)
                    for dc in range(-reach, reach + 1)
                    if dr * dr + dc * dc < radius * radius
                ],
                dtype=np.int64,
            ).reshape(-1, 2)
            rows = (new_cells[:, None, 0] + offsets[None, :, 0]).ravel()
            cols = (new_cells[:, None, 1] + offsets[None, :, 1]).ravel()
            inside = (rows >= 0) & (rows < self.height) & (cols >= 0) & (cols < self.width)
            blocked[rows[inside], cols[inside]] = True
        return CostGrid(overlay, self.safety_margin, blocked, overlay.unknown_mask(), self.unknown_cost)

    def is_traversable(self, cell: Cell) -> bool:
        return self.grid.in_bounds(cell) and not bool(self.blocked[cell[0], cell[1]])

    def is_point_traversable(self, point: Point2D) -> bool:
        return self.is_traversable(self.grid.world_to_cell(point))

    def flat_traversable(self) -> List[bool]:
        return (~self.blocked).ravel().tolist()

    def flat_cost_factor(self) -> List[float]:
        return np.where(self.unknown, self.unknown_cost, 1.0).ravel().tolist()

    def nearest_traversable(self, start: Cell, max_radius_cells: int) -> Optional[Cell]:
        """Closest traversable cell to ``start`` (breadth-first over a square
        ring search), used when the drone is already inside the inflated
        zone, e.g. after it stopped in front of a new obstacle."""
        if self.is_traversable(start):
            return start
        best: Optional[Cell] = None
        best_distance = math.inf
        for radius in range(1, max_radius_cells + 1):
            for dr in range(-radius, radius + 1):
                for dc in range(-radius, radius + 1):
                    if max(abs(dr), abs(dc)) != radius:
                        continue
                    cell = (start[0] + dr, start[1] + dc)
                    if not self.is_traversable(cell):
                        continue
                    if self.grid.is_occupied(cell):
                        continue
                    candidate = math.hypot(dr, dc)
                    if candidate < best_distance:
                        best, best_distance = cell, candidate
            if best is not None and best_distance <= radius:
                return best
        return best
