"""Basic 2D geometry used by every other component.

The module has no ROS dependencies so it can be unit-tested on its own.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, List, Sequence, Tuple


@dataclass(frozen=True)
class Point2D:
    """A point (or a vector) on the horizontal plane, metres."""

    x: float
    y: float

    def __sub__(self, other: "Point2D") -> "Point2D":
        return Point2D(self.x - other.x, self.y - other.y)

    def __add__(self, other: "Point2D") -> "Point2D":
        return Point2D(self.x + other.x, self.y + other.y)

    def scaled(self, factor: float) -> "Point2D":
        return Point2D(self.x * factor, self.y * factor)

    def norm(self) -> float:
        return math.hypot(self.x, self.y)

    def as_tuple(self) -> Tuple[float, float]:
        return (self.x, self.y)


def distance(a: Point2D, b: Point2D) -> float:
    """Euclidean distance between two points."""
    return math.hypot(a.x - b.x, a.y - b.y)


def waypoint_error(actual: Point2D, target: Point2D) -> float:
    """Waypoint reaching error, formula (8) of the guidelines.

    e = sqrt((x_actual - x_target)^2 + (y_actual - y_target)^2)
    """
    return math.sqrt((actual.x - target.x) ** 2 + (actual.y - target.y) ** 2)


def absolute_target(start: Point2D, offset: Point2D) -> Point2D:
    """Absolute target from an offset, formulas (3) and (4) of the guidelines.

    x_target = x0 - dx
    y_target = y0 - dy

    Note the minus sign: the offsets of the route table are subtracted from
    the actual start position of the drone.
    """
    return Point2D(start.x - offset.x, start.y - offset.y)


def absolute_route(start: Point2D, offsets: Iterable[Point2D]) -> List[Point2D]:
    """Convert a whole route M = [P1, ..., Pn] of offsets to absolute points."""
    return [absolute_target(start, offset) for offset in offsets]


def path_length(points: Sequence[Point2D]) -> float:
    """Sum of segment lengths of a polyline."""
    return sum(distance(points[i], points[i + 1]) for i in range(len(points) - 1))


def heading_change(a: Point2D, b: Point2D, c: Point2D) -> float:
    """Absolute change of direction at vertex b of polyline a-b-c, radians."""
    first = b - a
    second = c - b
    if first.norm() < 1e-9 or second.norm() < 1e-9:
        return 0.0
    angle = math.atan2(second.y, second.x) - math.atan2(first.y, first.x)
    angle = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return abs(angle)


def count_turns(points: Sequence[Point2D], min_angle_deg: float = 1.0) -> int:
    """Number of direction changes between consecutive segments."""
    threshold = math.radians(min_angle_deg)
    return sum(
        1
        for i in range(1, len(points) - 1)
        if heading_change(points[i - 1], points[i], points[i + 1]) > threshold
    )


def closest_point_on_segment(p: Point2D, a: Point2D, b: Point2D) -> Tuple[Point2D, float]:
    """Projection of p onto segment ab and the segment parameter t in [0, 1]."""
    ab = b - a
    length_sq = ab.x * ab.x + ab.y * ab.y
    if length_sq < 1e-12:
        return a, 0.0
    t = ((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / length_sq
    t = min(1.0, max(0.0, t))
    return Point2D(a.x + ab.x * t, a.y + ab.y * t), t


def normalize_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Yaw (rotation about Z) of a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
