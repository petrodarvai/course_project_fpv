"""Mission manager: ordered waypoints and switching of the current target.

The route M = [P1, ..., Pn] (formula 1) is stored as offsets; absolute
targets are computed once from the actual start position with formulas
(3)-(4). A waypoint is reached when the error (formula 8) is within the
tolerance; the result is recorded before the next target is selected.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Sequence

from .geometry import Point2D, absolute_route, waypoint_error


@dataclass
class WaypointRecord:
    index: int
    target: Point2D
    actual: Point2D
    error: float
    reached_at: float
    leg_duration: float

    def as_dict(self) -> dict:
        return {
            "index": self.index + 1,
            "target_x": round(self.target.x, 3),
            "target_y": round(self.target.y, 3),
            "actual_x": round(self.actual.x, 3),
            "actual_y": round(self.actual.y, 3),
            "error_m": round(self.error, 4),
            "reached_at_s": round(self.reached_at, 2),
            "leg_duration_s": round(self.leg_duration, 2),
        }


class MissionManager:
    MIN_WAYPOINTS = 4  # FR-4

    def __init__(self, offsets: Sequence[Point2D], tolerance: float) -> None:
        if len(offsets) < self.MIN_WAYPOINTS:
            raise ValueError(
                f"Route must contain at least {self.MIN_WAYPOINTS} waypoints, got {len(offsets)}"
            )
        if tolerance <= 0.0:
            raise ValueError("Tolerance must be positive")
        self.offsets = list(offsets)
        self.tolerance = tolerance
        self.start: Optional[Point2D] = None
        self.targets: List[Point2D] = []
        self.index = 0
        self.records: List[WaypointRecord] = []
        self._leg_started_at = 0.0

    def initialize(self, start: Point2D, now: float) -> List[Point2D]:
        """Fix the start position and compute absolute targets."""
        self.start = start
        self.targets = absolute_route(start, self.offsets)
        self.index = 0
        self.records = []
        self._leg_started_at = now
        return list(self.targets)

    @property
    def initialized(self) -> bool:
        return self.start is not None

    @property
    def is_complete(self) -> bool:
        return self.initialized and self.index >= len(self.targets)

    @property
    def current_target(self) -> Optional[Point2D]:
        if not self.initialized or self.is_complete:
            return None
        return self.targets[self.index]

    def error_to_current(self, position: Point2D) -> float:
        target = self.current_target
        if target is None:
            raise RuntimeError("No current target")
        return waypoint_error(position, target)

    def is_reached(self, position: Point2D) -> bool:
        return self.error_to_current(position) <= self.tolerance

    def leg_elapsed(self, now: float) -> float:
        return now - self._leg_started_at

    def record_and_advance(self, actual: Point2D, now: float) -> WaypointRecord:
        target = self.current_target
        if target is None:
            raise RuntimeError("Mission is already complete")
        record = WaypointRecord(
            index=self.index,
            target=target,
            actual=actual,
            error=waypoint_error(actual, target),
            reached_at=now,
            leg_duration=now - self._leg_started_at,
        )
        self.records.append(record)
        self.index += 1
        self._leg_started_at = now
        return record
