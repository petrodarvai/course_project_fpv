"""Planar rigid transform used to move points between the odom and map frames."""
from __future__ import annotations

import math
from dataclasses import dataclass

from .geometry import Point2D


@dataclass(frozen=True)
class Transform2D:
    """Pose of a child frame in a parent frame: p_parent = R(yaw) p_child + t."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def apply(self, point: Point2D) -> Point2D:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Point2D(self.x + c * point.x - s * point.y, self.y + s * point.x + c * point.y)

    def inverse(self) -> "Transform2D":
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Transform2D(-(c * self.x + s * self.y), s * self.x - c * self.y, -self.yaw)

    def compose(self, other: "Transform2D") -> "Transform2D":
        """self * other: first ``other`` (child in middle frame), then self."""
        origin = self.apply(Point2D(other.x, other.y))
        return Transform2D(origin.x, origin.y, self.yaw + other.yaw)
