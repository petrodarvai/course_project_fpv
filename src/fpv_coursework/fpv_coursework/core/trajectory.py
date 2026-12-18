"""Flown trajectory for visualisation (/executed_path)."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Tuple

Position3D = Tuple[float, float, float]


@dataclass
class TrackRecorder:
    """Keeps a thinned copy of the flown positions.

    A point is stored only after the drone moved ``min_step`` metres, so the
    track stays small while hovering; the oldest points are dropped after
    ``max_points``.
    """

    min_step: float = 0.05
    max_points: int = 5000

    def __post_init__(self) -> None:
        if self.min_step <= 0.0 or self.max_points < 2:
            raise ValueError("min_step must be positive and max_points >= 2")
        self.points: List[Position3D] = []

    def add(self, x: float, y: float, z: float) -> bool:
        if self.points:
            last = self.points[-1]
            if math.dist(last, (x, y, z)) < self.min_step:
                return False
        self.points.append((x, y, z))
        if len(self.points) > self.max_points:
            del self.points[0]
        return True

    def clear(self) -> None:
        self.points.clear()
