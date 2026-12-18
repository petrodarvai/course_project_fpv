"""LiDAR scan helpers: valid ranges, sector clearance and hit projection."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence

from .geometry import Point2D, normalize_angle


@dataclass(frozen=True)
class Scan:
    """Minimal subset of ``sensor_msgs/msg/LaserScan``."""

    ranges: Sequence[float]
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float

    def is_valid(self, value: float) -> bool:
        return math.isfinite(value) and self.range_min < value < self.range_max

    def beam_angle(self, index: int) -> float:
        return self.angle_min + index * self.angle_increment


def min_valid_range(scan: Scan) -> float:
    """Smallest correct LiDAR value (metric "minimum distance", table 7)."""
    values = [r for r in scan.ranges if scan.is_valid(r)]
    return min(values) if values else math.inf


def sector_clearance(scan: Scan, direction: float, half_width: float) -> float:
    """Minimum valid range inside a sector centred on ``direction``.

    ``direction`` is expressed in the scan frame (radians), so a direction of
    motion in the world must be converted by subtracting the drone yaw.
    """
    best = math.inf
    for index, value in enumerate(scan.ranges):
        if not scan.is_valid(value):
            continue
        if abs(normalize_angle(scan.beam_angle(index) - direction)) <= half_width:
            best = min(best, value)
    return best


def scan_to_points(
    scan: Scan,
    sensor_position: Point2D,
    sensor_yaw: float,
    max_range: float,
) -> List[Point2D]:
    """World coordinates of LiDAR hits closer than ``max_range``."""
    points: List[Point2D] = []
    for index, value in enumerate(scan.ranges):
        if not scan.is_valid(value) or value > max_range:
            continue
        angle = sensor_yaw + scan.beam_angle(index)
        points.append(
            Point2D(
                sensor_position.x + value * math.cos(angle),
                sensor_position.y + value * math.sin(angle),
            )
        )
    return points
