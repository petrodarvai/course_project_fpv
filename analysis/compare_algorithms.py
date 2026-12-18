"""Algorithms A-D of the guidelines (table 10) on the maps recorded in flight.

Every plan of the T2-T4 runs stores the map it was built on, so all algorithms
solve the same start/goal tasks offline. Output: results/tables/algorithms.csv

    python analysis/compare_algorithms.py
"""
import csv
import json
import statistics
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "fpv_coursework"))
from fpv_coursework.core.geometry import Point2D  # noqa: E402
from fpv_coursework.core.grid_map import GridMap  # noqa: E402
from fpv_coursework.core.planning.factory import ALGORITHMS, create_planner  # noqa: E402
from fpv_coursework.core.route_planner import RoutePlanner  # noqa: E402
from fpv_coursework.core.transform2d import Transform2D  # noqa: E402

RUNS = ("t2_run1", "t3_run1", "t4_run1")
REPEATS = 5


def tasks():
    for run in RUNS:
        folder = ROOT / "results" / "runs" / run
        for line in (folder / "plans.jsonl").read_text(encoding="utf-8").splitlines():
            entry = json.loads(line)
            if entry.get("type") != "plan" or entry.get("replan"):
                continue  # initial plans of the legs: the start is in free space
            data = np.load(folder / "maps" / f"plan_{entry['plan_id']:02d}.npz")
            height, width = data["values"].shape
            grid = GridMap(width, height, float(data["resolution"]), *map(float, data["origin"]),
                           data["values"].ravel())
            to_map = Transform2D(*map(float, data["map_to_odom"]))
            points = entry["summary"]["points"]
            yield run, entry["leg"], grid, to_map.apply(Point2D(*points[0])), to_map.apply(Point2D(*points[-1]))


def main() -> None:
    cases = list(tasks())
    rows = []
    for code in ALGORITHMS:
        planner = RoutePlanner(create_planner(code), 0.8, "until_converged")
        cells, raw, smooth, times = 0, 0.0, 0.0, []
        for _, _, grid, start, goal in cases:
            runs = []
            for _ in range(REPEATS):
                began = time.perf_counter()
                plan = planner.plan(grid, start, goal)
                runs.append((time.perf_counter() - began) * 1000.0)
            if not plan.success:
                raise SystemExit(f"{code}: {plan.reason}")
            info = plan.summary()
            cells += info["expanded_cells"]
            raw += info["raw_length_m"]
            smooth += info["length_m"]
            times.append(statistics.median(runs))
        rows.append({"code": code, "algorithm": ALGORITHMS[code].name, "tasks": len(cases),
                     "expanded_cells": cells, "raw_length_m": round(raw, 2),
                     "length_m": round(smooth, 2), "time_ms_mean": round(statistics.mean(times), 1)})
        print(rows[-1])
    with open(ROOT / "results" / "tables" / "algorithms.csv", "w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
