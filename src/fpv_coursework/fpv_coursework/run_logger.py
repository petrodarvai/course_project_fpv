"""Experiment logging (FR-13): events, telemetry, plans and the summary.

Every run gets its own directory ``<results_dir>/<run_id>/``:

* ``events.csv``     - state changes, commands, errors;
* ``telemetry.csv``  - position, commanded velocity, LiDAR values;
* ``plans.jsonl``    - every published path with its indicators;
* ``maps/``          - occupancy map snapshots used for planning;
* ``summary.json``   - indicators of table 7 and the mission result.
"""
from __future__ import annotations

import csv
import json
import os
from pathlib import Path
from typing import Iterable, Optional

import numpy as np


EXPERIMENT_FIELDS = (
    "run_id", "scenario", "route", "safety_margin", "max_speed", "result", "success",
    "waypoints_reached", "planned_length_m", "flown_route_length_m", "travelled_m",
    "planning_time_ms_mean", "planning_time_ms_total", "replanning_time_ms_mean",
    "expanded_cells", "orthogonal_steps", "diagonal_steps", "turns", "replans",
    "mission_time_s", "min_lidar_m", "waypoint_error_mean_m", "waypoint_error_max_m",
)


def experiment_row(summary: dict) -> dict:
    """One line of the shared experiments table from a run summary."""
    replans = [p["planning_time_ms"] for p in summary.get("plans", [])
               if p.get("replan") and p.get("success") and p.get("planning_time_ms") is not None]
    row = {field: summary.get(field) for field in EXPERIMENT_FIELDS}
    row["replanning_time_ms_mean"] = round(sum(replans) / len(replans), 2) if replans else None
    return row


def append_experiment(path: str, summary: dict) -> None:
    """Appends the run to ``path`` (results/experiments.csv), header on creation."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    new = not target.exists() or target.stat().st_size == 0
    with open(target, "a", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=EXPERIMENT_FIELDS)
        if new:
            writer.writeheader()
        writer.writerow({k: "" if v is None else v for k, v in experiment_row(summary).items()})


class RunLogger:
    TELEMETRY_FIELDS = (
        "t", "state", "leg", "x", "y", "z", "yaw", "vx_cmd", "vy_cmd", "vz_cmd",
        "min_lidar", "ahead_lidar",
    )

    def __init__(self, results_dir: str, run_id: str, writer: str) -> None:
        self.directory = Path(results_dir) / run_id
        self.directory.mkdir(parents=True, exist_ok=True)
        self.writer = writer
        self._events = self._open_csv(f"events_{writer}.csv", ("t", "source", "kind", "message"))
        self._telemetry = None

    def _open_csv(self, name: str, header: Iterable[str]):
        path = self.directory / name
        new = not path.exists()
        handle = open(path, "a", newline="", encoding="utf-8")
        writer = csv.writer(handle)
        if new:
            writer.writerow(header)
        return handle, writer

    def event(self, t: float, kind: str, message: str) -> None:
        handle, writer = self._events
        writer.writerow([f"{t:.3f}", self.writer, kind, message])
        handle.flush()

    def telemetry(self, row: dict) -> None:
        if self._telemetry is None:
            self._telemetry = self._open_csv("telemetry.csv", self.TELEMETRY_FIELDS)
        handle, writer = self._telemetry
        writer.writerow([self._fmt(row.get(field)) for field in self.TELEMETRY_FIELDS])

    def plan(self, entry: dict) -> None:
        with open(self.directory / "plans.jsonl", "a", encoding="utf-8") as file:
            file.write(json.dumps(entry, ensure_ascii=False) + "\n")

    def map_snapshot(
        self,
        name: str,
        values: np.ndarray,
        resolution: float,
        origin_x: float,
        origin_y: float,
        to_odom: Optional[tuple] = None,
    ) -> None:
        folder = self.directory / "maps"
        folder.mkdir(exist_ok=True)
        np.savez_compressed(
            folder / f"{name}.npz",
            values=values.astype(np.int8),
            resolution=resolution,
            origin=np.array([origin_x, origin_y]),
            map_to_odom=np.array(to_odom if to_odom is not None else (0.0, 0.0, 0.0)),
        )

    def write_json(self, name: str, content: dict) -> None:
        path = self.directory / name
        tmp = path.with_suffix(".tmp")
        with open(tmp, "w", encoding="utf-8") as file:
            json.dump(content, file, ensure_ascii=False, indent=2)
        os.replace(tmp, path)

    def close(self) -> None:
        for item in (self._events, self._telemetry):
            if item is not None:
                item[0].close()

    @staticmethod
    def _fmt(value) -> str:
        if value is None:
            return ""
        if isinstance(value, float):
            return f"{value:.4f}"
        return str(value)
