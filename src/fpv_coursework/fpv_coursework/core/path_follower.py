"""Path following: horizontal velocity commands along a polyline (FR-7).

The follower tracks a "carrot" point a fixed look-ahead distance ahead of the
drone's projection on the path. The commanded speed is a function of the
distance to the current waypoint (it decreases on approach), is reduced in
front of sharp turns and never exceeds the speed limit of the variant.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence

from .geometry import Point2D, closest_point_on_segment, distance, heading_change


@dataclass(frozen=True)
class FollowerConfig:
    max_speed: float = 0.6          # variant 7 speed limit, m/s
    min_speed: float = 0.1          # keeps the drone moving near the goal
    approach_gain: float = 0.8      # v = k * d near the waypoint, 1/s
    lookahead: float = 0.5          # carrot distance along the path, m
    turn_angle_deg: float = 30.0    # vertices sharper than this slow the drone
    turn_speed: float = 0.25        # speed at a sharp vertex, m/s
    turn_gain: float = 0.6          # speed growth with distance to the vertex
    tolerance: float = 0.20         # waypoint reaching tolerance, m

    def validate(self) -> None:
        if not 0.0 < self.min_speed <= self.max_speed:
            raise ValueError("Speeds must satisfy 0 < min_speed <= max_speed")
        if self.lookahead <= 0.0 or self.tolerance <= 0.0:
            raise ValueError("Look-ahead and tolerance must be positive")


@dataclass
class FollowCommand:
    vx: float
    vy: float
    speed: float
    distance_to_goal: float
    reached: bool
    carrot: Optional[Point2D] = None


class PathFollower:
    """Stateful follower of one path (one leg between two waypoints)."""

    def __init__(self, config: FollowerConfig) -> None:
        config.validate()
        self.config = config
        self.points: List[Point2D] = []
        self.segment = 0

    def set_path(self, points: Sequence[Point2D]) -> None:
        if len(points) < 1:
            raise ValueError("Path must contain at least one point")
        self.points = list(points)
        self.segment = 0

    def clear(self) -> None:
        self.points = []
        self.segment = 0

    @property
    def has_path(self) -> bool:
        return bool(self.points)

    @property
    def goal(self) -> Optional[Point2D]:
        return self.points[-1] if self.points else None

    def remaining_points(self) -> List[Point2D]:
        """Vertices still ahead of the drone (used for block checks)."""
        return self.points[self.segment + 1:]

    def compute(self, position: Point2D) -> FollowCommand:
        if not self.points:
            return FollowCommand(0.0, 0.0, 0.0, math.inf, False)
        goal = self.points[-1]
        distance_to_goal = distance(position, goal)
        if distance_to_goal <= self.config.tolerance:
            return FollowCommand(0.0, 0.0, 0.0, distance_to_goal, True, goal)

        self._advance_segment(position)
        carrot = self._carrot(position)
        speed = self._speed(position, distance_to_goal)
        direction_x = carrot.x - position.x
        direction_y = carrot.y - position.y
        norm = math.hypot(direction_x, direction_y)
        if norm < 1e-6:
            direction_x, direction_y = goal.x - position.x, goal.y - position.y
            norm = math.hypot(direction_x, direction_y)
        vx = direction_x / norm * speed
        vy = direction_y / norm * speed
        return FollowCommand(vx, vy, speed, distance_to_goal, False, carrot)

    # ------------------------------------------------------------------ #
    def _advance_segment(self, position: Point2D) -> None:
        """Move to the next segment once the projection reaches its end.

        Progress is monotonic: the follower never returns to a segment it has
        already completed, which avoids oscillation on sharp corners."""
        while self.segment < len(self.points) - 2:
            a, b = self.points[self.segment], self.points[self.segment + 1]
            _, t = closest_point_on_segment(position, a, b)
            next_a, next_b = self.points[self.segment + 1], self.points[self.segment + 2]
            _, next_t = closest_point_on_segment(position, next_a, next_b)
            near_vertex = distance(position, b) < self.config.lookahead
            if t >= 1.0 or (near_vertex and next_t > 0.0):
                self.segment += 1
            else:
                break

    def _carrot(self, position: Point2D) -> Point2D:
        if len(self.points) == 1:
            return self.points[0]
        a, b = self.points[self.segment], self.points[self.segment + 1]
        projection, _ = closest_point_on_segment(position, a, b)
        remaining = self.config.lookahead
        current = projection
        index = self.segment + 1
        while index < len(self.points):
            target = self.points[index]
            step = distance(current, target)
            if step >= remaining:
                ratio = remaining / step if step > 0 else 0.0
                return Point2D(
                    current.x + (target.x - current.x) * ratio,
                    current.y + (target.y - current.y) * ratio,
                )
            remaining -= step
            current = target
            index += 1
        return self.points[-1]

    def _speed(self, position: Point2D, distance_to_goal: float) -> float:
        cfg = self.config
        speed = min(cfg.max_speed, max(cfg.min_speed, cfg.approach_gain * distance_to_goal))
        vertex = self.segment + 1
        if vertex < len(self.points) - 1:
            angle = heading_change(
                self.points[vertex - 1], self.points[vertex], self.points[vertex + 1]
            )
            if angle > math.radians(cfg.turn_angle_deg):
                to_vertex = distance(position, self.points[vertex])
                speed = min(speed, cfg.turn_speed + cfg.turn_gain * to_vertex)
        return max(cfg.min_speed, min(cfg.max_speed, speed))
