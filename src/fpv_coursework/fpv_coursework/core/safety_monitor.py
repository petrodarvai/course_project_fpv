"""Safety monitor: data freshness, obstacle proximity and time limits.

Implements the checks of section 8.5: missing odometry, LiDAR, map or TF,
take-off / leg / mission time-outs and approaching an obstacle closer than
the stop or the critical distance (FR-10, FR-12).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional

from .lidar import Scan, sector_clearance, min_valid_range


class ObstacleLevel(Enum):
    CLEAR = "clear"
    STOP = "stop"          # obstacle ahead closer than stop distance
    CRITICAL = "critical"  # anything closer than the critical distance


@dataclass(frozen=True)
class SafetyConfig:
    odometry_timeout: float = 1.0
    scan_timeout: float = 1.0
    map_timeout: float = 10.0
    takeoff_timeout: float = 60.0
    leg_timeout: float = 120.0
    mission_timeout: float = 600.0
    replan_timeout: float = 15.0
    stop_distance: float = 0.6
    critical_distance: float = 0.3
    sector_half_width_deg: float = 30.0

    def validate(self) -> None:
        if not 0.0 < self.critical_distance < self.stop_distance:
            raise ValueError("Require 0 < critical_distance < stop_distance")
        for name in (
            "odometry_timeout", "scan_timeout", "map_timeout", "takeoff_timeout",
            "leg_timeout", "mission_timeout", "replan_timeout",
        ):
            if getattr(self, name) <= 0.0:
                raise ValueError(f"{name} must be positive")


@dataclass
class SafetyMonitor:
    config: SafetyConfig
    last_seen: Dict[str, float] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.config.validate()

    def mark(self, source: str, now: float) -> None:
        self.last_seen[source] = now

    def stale_sources(self, now: float, sources: Dict[str, float]) -> List[str]:
        """Names of sources whose last message is older than their timeout.

        ``sources`` maps a source name to its timeout, seconds."""
        stale = []
        for name, timeout in sources.items():
            seen = self.last_seen.get(name)
            if seen is None or now - seen > timeout:
                stale.append(name)
        return stale

    def flight_data_stale(self, now: float) -> List[str]:
        return self.stale_sources(
            now,
            {"odometry": self.config.odometry_timeout, "scan": self.config.scan_timeout},
        )

    def obstacle_level(
        self,
        scan: Scan,
        motion_direction_world: Optional[float],
        yaw: float,
    ) -> ObstacleLevel:
        """Classify the proximity of obstacles.

        CRITICAL when any valid beam is below the critical distance, STOP
        when the sector around the direction of motion is below the stop
        distance, CLEAR otherwise."""
        if min_valid_range(scan) < self.config.critical_distance:
            return ObstacleLevel.CRITICAL
        if motion_direction_world is None:
            return ObstacleLevel.CLEAR
        ahead = sector_clearance(
            scan,
            motion_direction_world - yaw,
            math.radians(self.config.sector_half_width_deg),
        )
        if ahead < self.config.stop_distance:
            return ObstacleLevel.STOP
        return ObstacleLevel.CLEAR

    def timed_out(self, started_at: Optional[float], now: float, limit: float) -> bool:
        return started_at is not None and now - started_at > limit
