"""Loading and validation of routes, scenarios and variant parameters.

Routes and test scenarios live in YAML files, so a new route, a new
obstacle layout or a new trigger is added without changing code (NFR-2,
NFR-9).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Union

import yaml

from .geometry import Point2D

PathLike = Union[str, Path]

TRIGGER_TYPES = ("before_takeoff", "progress")


@dataclass(frozen=True)
class Trigger:
    """When an obstacle appears.

    * ``before_takeoff`` - spawned as soon as the scenario starts (T3);
    * ``progress`` - spawned in flight when the drone flies towards waypoint
      ``waypoint`` (1-based) and has moved at least ``min_travel`` metres
      from the position where that leg started (T4).
    """

    type: str
    waypoint: int = 1
    min_travel: float = 0.0


@dataclass(frozen=True)
class ObstacleSpec:
    name: str
    x: float
    y: float
    size_x: float
    size_y: float
    height: float
    trigger: Trigger


@dataclass(frozen=True)
class Scenario:
    name: str
    description: str
    obstacles: List[ObstacleSpec] = field(default_factory=list)


def _read_yaml(path: PathLike) -> dict:
    with open(path, encoding="utf-8") as file:
        content = yaml.safe_load(file)
    if not isinstance(content, dict):
        raise ValueError(f"{path}: expected a mapping at the top level")
    return content


def parse_routes(content: dict) -> Dict[str, List[Point2D]]:
    routes = content.get("routes")
    if not isinstance(routes, dict) or not routes:
        raise ValueError("Routes file must contain a non-empty 'routes' mapping")
    parsed: Dict[str, List[Point2D]] = {}
    for code, points in routes.items():
        if not isinstance(points, list) or not points:
            raise ValueError(f"Route {code}: expected a list of [dx, dy] pairs")
        offsets = []
        for point in points:
            if not isinstance(point, (list, tuple)) or len(point) != 2:
                raise ValueError(f"Route {code}: bad point {point!r}")
            offsets.append(Point2D(float(point[0]), float(point[1])))
        parsed[str(code)] = offsets
    return parsed


def load_routes(path: PathLike) -> Dict[str, List[Point2D]]:
    return parse_routes(_read_yaml(path))


def load_route(path: PathLike, code: str) -> List[Point2D]:
    routes = load_routes(path)
    if code not in routes:
        raise ValueError(f"Route {code} not found, available: {sorted(routes)}")
    return routes[code]


def parse_scenario(content: dict) -> Scenario:
    obstacles = []
    for index, item in enumerate(content.get("obstacles") or []):
        trigger_content = item.get("trigger") or {"type": "before_takeoff"}
        trigger = Trigger(
            type=str(trigger_content.get("type", "before_takeoff")),
            waypoint=int(trigger_content.get("waypoint", 1)),
            min_travel=float(trigger_content.get("min_travel", 0.0)),
        )
        if trigger.type not in TRIGGER_TYPES:
            raise ValueError(f"Obstacle {index}: unknown trigger type '{trigger.type}'")
        if trigger.waypoint < 1:
            raise ValueError(f"Obstacle {index}: waypoint numbers start from 1")
        size = item.get("size", [0.4, 0.4, 3.0])
        obstacle = ObstacleSpec(
            name=str(item.get("name", f"obstacle_{index + 1}")),
            x=float(item["x"]),
            y=float(item["y"]),
            size_x=float(size[0]),
            size_y=float(size[1]),
            height=float(size[2]),
            trigger=trigger,
        )
        if min(obstacle.size_x, obstacle.size_y, obstacle.height) <= 0.0:
            raise ValueError(f"Obstacle {obstacle.name}: sizes must be positive")
        obstacles.append(obstacle)
    return Scenario(
        name=str(content.get("name", "unnamed")),
        description=str(content.get("description", "")),
        obstacles=obstacles,
    )


def load_scenario(path: PathLike) -> Scenario:
    return parse_scenario(_read_yaml(path))


def validate_variant_parameters(safety_margin: float, max_speed: float, tolerance: float) -> None:
    """Limits from section 9: margin >= 0.3 m, speed 0.3..1.0 m/s."""
    if safety_margin < 0.3:
        raise ValueError(f"Safety margin {safety_margin} m is below the 0.3 m minimum")
    if not 0.3 <= max_speed <= 1.0:
        raise ValueError(f"Speed limit {max_speed} m/s is outside 0.3..1.0 m/s")
    if tolerance <= 0.0:
        raise ValueError("Waypoint tolerance must be positive")
