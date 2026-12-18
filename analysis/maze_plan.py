"""Plan of the standard ArduPilot world maze.sdf with route R07.

Shows why the start (9; 9) of lab 2 does not fit the route and where the start
(8.4; 1.6) is. Output: results/figures/maze_plan.png, results/tables/maze_start.csv

    python analysis/maze_plan.py
"""
import csv
import math
import sys
from pathlib import Path

import yaml

import analyze as a
from matplotlib.patches import Rectangle

# Wall axes of ardupilot_gz_gazebo/worlds/maze.sdf: x1, y1, x2, y2; thickness 0.2 m
WALLS = [(-10, -10, -10, 10), (-10, -10, 10, -10), (10, -10, 10, 7), (-10, 10, 10, 10), (-7, -7, 10, -7),
         (-7, -7, -7, 7), (-4, -4, 10, -4), (-4, -4, -4, 4), (-1, -1, 10, -1), (-1, -1, -1, 7),
         (-4, 7, -4, 10), (-1, 4, 1, 4), (2, 7, 10, 7), (5, 2, 5, 7)]
HALF = 0.1
STARTS = {"lab": (9.0, 9.0), "coursework": (8.4, 1.6)}
MARGIN = 0.8


def clearance(x: float, y: float) -> float:
    """Distance from a point to the nearest wall surface (negative inside a wall)."""
    best = math.inf
    for x1, y1, x2, y2 in WALLS:
        dx, dy = x2 - x1, y2 - y1
        t = min(1.0, max(0.0, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(x - x1 - t * dx, y - y1 - t * dy) - HALF)
    return best


def main() -> None:
    routes = yaml.safe_load((a.ROOT / "src/fpv_coursework/config/routes.yaml").read_text(encoding="utf-8"))
    offsets = routes.get("routes", routes)["R07"]
    rows = []
    fig, ax = a.plt.subplots(figsize=(8.6, 7.6))
    for x1, y1, x2, y2 in WALLS:
        ax.add_patch(Rectangle((x1 - HALF, y1 - HALF), x2 - x1 + 2 * HALF, y2 - y1 + 2 * HALF,
                               color="#333333", linewidth=0, zorder=3))
    for key, color, label in (("lab", a.SERIES[1], "старт (9; 9) з лабораторної 2"),
                              ("coursework", a.SERIES[0], "старт (8,4; 1,6) у проєкті")):
        x0, y0 = STARTS[key]
        points = [(x0, y0)] + [(x0 - dx, y0 - dy) for dx, dy in offsets]
        ax.plot(*zip(*points), color=color, linewidth=1.5, linestyle="--", zorder=4)
        ax.plot(x0, y0, marker="s", markersize=10, color=color, markeredgecolor="white", linestyle="none",
                zorder=6, label=label)
        for i, (x, y) in enumerate(points[1:], 1):
            c = clearance(x, y)
            rows.append({"start": key, "point": f"P{i}", "x": round(x, 2), "y": round(y, 2), "clearance_m": round(c, 2)})
            good = c >= MARGIN
            ax.plot(x, y, marker="o" if good else "X", markersize=9 if good else 12, linestyle="none",
                    color=a.SERIES[2] if good else "#c62828", markeredgecolor="white", zorder=7)
            ax.annotate(f"P{i}", (x, y), xytext=(7, 5), textcoords="offset points", fontsize=10,
                        fontweight="bold", zorder=8)
    ax.plot([], [], marker="o", markersize=9, color=a.SERIES[2], linestyle="none", label="точка: до стіни ≥ 0,8 м")
    ax.plot([], [], marker="X", markersize=11, color="#c62828", linestyle="none", label="точка: до стіни < 0,8 м")
    ax.set_xlim(-10.6, 10.8)
    ax.set_ylim(-10.6, 10.9)
    ax.set_aspect("equal")
    ax.set_xlabel("x, м")
    ax.set_ylabel("y, м")
    ax.set_title("Світ maze.sdf і маршрут R07 від двох стартів")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.08), ncol=2, fontsize=9)
    a.FIGURES.mkdir(parents=True, exist_ok=True)
    a.save(fig, "maze_plan.png")
    a.write_csv("maze_start.csv", rows)
    for row in rows:
        print(row)


if __name__ == "__main__":
    sys.exit(main())
