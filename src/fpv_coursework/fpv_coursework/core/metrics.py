"""Collection of the experiment indicators of table 7."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional

from .geometry import Point2D, distance
from .mission_manager import WaypointRecord


@dataclass
class MissionMetrics:
    """Accumulates mission indicators while the drone flies."""

    min_step: float = 0.01  # odometry noise below this is not counted, m
    travelled: float = 0.0
    min_lidar: float = math.inf
    replans: int = 0
    plans: List[dict] = field(default_factory=list)
    waypoints: List[WaypointRecord] = field(default_factory=list)
    takeoff_started_at: Optional[float] = None
    landed_at: Optional[float] = None
    success: bool = False
    result: str = "not_started"
    _last_position: Optional[Point2D] = None

    def add_position(self, position: Point2D) -> None:
        """Travelled distance = sum of displacements by odometry."""
        if self._last_position is None:
            self._last_position = position
            return
        step = distance(self._last_position, position)
        if step >= self.min_step:
            self.travelled += step
            self._last_position = position

    def add_lidar(self, value: float) -> None:
        if math.isfinite(value):
            self.min_lidar = min(self.min_lidar, value)

    def add_plan(self, plan_summary: dict, leg: int, replan: bool, reason: str) -> None:
        entry = dict(plan_summary)
        entry.update({"leg": leg + 1, "replan": replan, "trigger": reason})
        self.plans.append(entry)
        if replan:
            self.replans += 1

    def initial_plans(self) -> List[dict]:
        """First successful plan of every leg (the "initial route")."""
        first: Dict[int, dict] = {}
        for plan in self.plans:
            if plan.get("success") and plan["leg"] not in first:
                first[plan["leg"]] = plan
        return [first[leg] for leg in sorted(first)]

    def final_plans(self) -> List[dict]:
        """Last successful plan of every leg (the route actually flown)."""
        last: Dict[int, dict] = {}
        for plan in self.plans:
            if plan.get("success"):
                last[plan["leg"]] = plan
        return [last[leg] for leg in sorted(last)]

    def summary(self) -> dict:
        initial = self.initial_plans()
        final = self.final_plans()
        successful = [p for p in self.plans if p.get("success")]
        errors = [w.error for w in self.waypoints]
        duration = (
            self.landed_at - self.takeoff_started_at
            if self.landed_at is not None and self.takeoff_started_at is not None
            else None
        )
        return {
            "result": self.result,
            "success": self.success,
            "waypoints_reached": len(self.waypoints),
            "planned_length_m": round(sum(p["length_m"] for p in initial), 3),
            "flown_route_length_m": round(sum(p["length_m"] for p in final), 3),
            "travelled_m": round(self.travelled, 3),
            "planning_time_ms_total": round(sum(p["planning_time_ms"] for p in successful), 2),
            "planning_time_ms_mean": round(
                sum(p["planning_time_ms"] for p in successful) / len(successful), 2
            ) if successful else None,
            "expanded_cells": sum(p["expanded_cells"] for p in initial),
            "expanded_cells_all": sum(p["expanded_cells"] for p in self.plans),
            "orthogonal_steps": sum(p["orthogonal_steps"] for p in initial),
            "diagonal_steps": sum(p["diagonal_steps"] for p in initial),
            "turns": sum(p["turns"] for p in initial),
            "replans": self.replans,
            "plans_total": len(self.plans),
            "mission_time_s": round(duration, 2) if duration is not None else None,
            "min_lidar_m": None if math.isinf(self.min_lidar) else round(self.min_lidar, 3),
            "min_planned_clearance_m": min(
                (p["min_clearance_m"] for p in initial if p.get("min_clearance_m") is not None),
                default=None,
            ),
            "waypoint_error_mean_m": round(sum(errors) / len(errors), 4) if errors else None,
            "waypoint_error_max_m": round(max(errors), 4) if errors else None,
            "waypoints": [w.as_dict() for w in self.waypoints],
        }
