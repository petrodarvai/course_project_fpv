"""Processing of the test runs: tables of indicators and figures for the
explanatory note.

    python analysis/analyze.py            (from the coursework folder)

Input:  results/runs/<run_id>/{summary.json, plans.jsonl, telemetry.csv,
        route.json, maps/plan_XX.npz}
Output: results/tables/*.csv, results/figures/*.png
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.ticker
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / "results" / "runs"
TABLES = ROOT / "results" / "tables"
FIGURES = ROOT / "results" / "figures"
sys.path.insert(0, str(ROOT / "src" / "fpv_coursework"))
from fpv_coursework.core.grid_map import dilate  # noqa: E402

# Reference categorical palette, fixed order (blue, orange, aqua, yellow).
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600"]
VIOLET = "#6c5ce7"          # static obstacle (the dynamic one is orange)
TEXT = "#191919"
TEXT_2 = "#666666"
GRID = "#e6e6e6"
AIRBORNE = {"CLIMBING", "REQUESTING_PATH", "FOLLOWING_PATH", "WAITING_FOR_PATH", "WAYPOINT_HOLD"}

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 10,
    "axes.edgecolor": "#b3b3b3",
    "axes.labelcolor": TEXT,
    "axes.titlesize": 11,
    "axes.titleweight": "bold",
    "xtick.color": TEXT_2,
    "ytick.color": TEXT_2,
    "axes.grid": True,
    "grid.color": GRID,
    "grid.linewidth": 0.8,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "legend.frameon": False,
    "savefig.dpi": 200,
    "savefig.bbox": "tight",
})

SCENARIO_NAMES = {
    "t2_no_obstacle": "T2: без додаткової перешкоди",
    "t3_static": "T3: статична перешкода",
    "t4_dynamic": "T4: статична і динамічна перешкоди",
}


# --------------------------------------------------------------------------- #
# Loading
# --------------------------------------------------------------------------- #
def load_run(run_dir: Path) -> dict | None:
    summary_file = run_dir / "summary.json"
    if not summary_file.exists():
        return None
    run = {"id": run_dir.name, "dir": run_dir,
           "summary": json.loads(summary_file.read_text(encoding="utf-8"))}
    route_file = run_dir / "route.json"
    run["route"] = json.loads(route_file.read_text(encoding="utf-8")) if route_file.exists() else None
    plans_file = run_dir / "plans.jsonl"
    entries = [json.loads(line) for line in plans_file.read_text(encoding="utf-8").splitlines()
               if line.strip()] if plans_file.exists() else []
    run["plans"] = [e for e in entries if e.get("type") == "plan" and "summary" in e]
    run["failed_plans"] = [e for e in entries if e.get("type") != "plan"]
    run["telemetry"] = load_telemetry(run_dir / "telemetry.csv")
    return run


def comma(value, digits: int = 1) -> str:
    """Ukrainian decimal comma."""
    return f"{value:.{digits}f}".replace(".", ",")


def save(fig, name: str) -> None:
    """Saves a figure with decimal commas on all numeric axes."""
    formatter = matplotlib.ticker.FuncFormatter(lambda v, _: f"{v:g}".replace(".", ",").replace("-", "−"))
    for ax in fig.axes:
        for axis in (ax.xaxis, ax.yaxis):
            if type(axis.get_major_formatter()) is matplotlib.ticker.ScalarFormatter:
                axis.set_major_formatter(formatter)
    fig.savefig(FIGURES / name)


def load_telemetry(path: Path) -> list[dict]:
    if not path.exists():
        return []
    rows = []
    with path.open(encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            parsed = {"state": row["state"]}
            for key, value in row.items():
                if key == "state":
                    continue
                parsed[key] = float(value) if value not in ("", None) else math.nan
            rows.append(parsed)
    return rows


def load_runs() -> dict[str, dict]:
    runs = {}
    for run_dir in sorted(RUNS.iterdir() if RUNS.exists() else []):
        run = load_run(run_dir)
        if run is not None:
            runs[run["id"]] = run
    return runs


def load_map(run: dict, plan_id: int):
    path = run["dir"] / "maps" / f"plan_{plan_id:02d}.npz"
    if not path.exists():
        return None
    data = np.load(path)
    return {key: data[key] for key in data.files}


# --------------------------------------------------------------------------- #
# Tables
# --------------------------------------------------------------------------- #
def write_csv(name: str, rows: list[dict]) -> None:
    if not rows:
        return
    TABLES.mkdir(parents=True, exist_ok=True)
    with (TABLES / name).open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def summary_row(run: dict) -> dict:
    s = run["summary"]
    return {
        "run_id": run["id"],
        "scenario": s.get("scenario"),
        "safety_margin_m": s.get("safety_margin"),
        "result": s.get("result"),
        "success": s.get("success"),
        "waypoints_reached": s.get("waypoints_reached"),
        "planned_length_m": s.get("planned_length_m"),
        "travelled_m": s.get("travelled_m"),
        "planning_time_ms_mean": s.get("planning_time_ms_mean"),
        "planning_time_ms_total": s.get("planning_time_ms_total"),
        "expanded_cells": s.get("expanded_cells_all"),
        "orthogonal_steps": s.get("orthogonal_steps"),
        "diagonal_steps": s.get("diagonal_steps"),
        "turns": s.get("turns"),
        "replans": s.get("replans"),
        "mission_time_s": s.get("mission_time_s"),
        "min_lidar_m": s.get("min_lidar_m"),
        "min_planned_clearance_m": s.get("min_planned_clearance_m"),
        "waypoint_error_mean_m": s.get("waypoint_error_mean_m"),
        "waypoint_error_max_m": s.get("waypoint_error_max_m"),
    }


def build_tables(runs: dict[str, dict]) -> None:
    write_csv("runs_summary.csv", [summary_row(run) for run in runs.values()])
    waypoint_rows, plan_rows = [], []
    for run in runs.values():
        for wp in run["summary"].get("waypoints", []):
            waypoint_rows.append({"run_id": run["id"], **wp})
        for plan in run["plans"]:
            s = plan["summary"]
            plan_rows.append({
                "run_id": run["id"], "plan_id": plan["plan_id"], "leg": plan["leg"] + 1,
                "trigger": plan["trigger"], "replan": plan["replan"], "t_s": plan["t"],
                "length_m": s["length_m"], "raw_length_m": s["raw_length_m"],
                "vertices": len(s["points"]), "planning_time_ms": s["planning_time_ms"],
                "search_time_ms": s["search_time_ms"], "expanded_cells": s["expanded_cells"],
                "orthogonal_steps": s["orthogonal_steps"], "diagonal_steps": s["diagonal_steps"],
                "turns": s["turns"], "smoothing_iterations": s["smoothing_iterations"],
                "min_clearance_m": s["min_clearance_m"],
            })
    write_csv("waypoints.csv", waypoint_rows)
    write_csv("plans.csv", plan_rows)
    t5 = [summary_row(run) for run in t5_runs(runs)]
    write_csv("t5_safety_margin.csv", t5)


def t5_runs(runs: dict[str, dict]) -> list[dict]:
    """Runs of the parameter study: T3/T4 with margins 0.7, 0.8, 0.9."""
    selected = []
    for scenario, base in (("t3_static", "t3"), ("t4_dynamic", "t4")):
        for margin, run_id in ((0.7, f"t5_{base}_m0.7"), (0.8, f"{base}_run1"), (0.9, f"t5_{base}_m0.9")):
            if run_id in runs:
                selected.append(runs[run_id])
    return selected


# --------------------------------------------------------------------------- #
# Figures
# --------------------------------------------------------------------------- #
def draw_map(ax, grid: dict, colors=("#dbdbdb", "#ffffff", "#262626"), only_occupied: bool = False) -> None:
    """Occupancy grid in the odom frame (p_map = T * p_odom)."""
    values = grid["values"].astype(float)
    res = float(grid["resolution"])
    ox, oy = grid["origin"]
    tx, ty, yaw = grid["map_to_odom"]
    rows, cols = values.shape
    xs = ox + np.arange(cols + 1) * res
    ys = oy + np.arange(rows + 1) * res
    mx, my = np.meshgrid(xs, ys)
    c, s = math.cos(yaw), math.sin(yaw)
    # inverse transform: p_odom = R^T (p_map - t)
    dx, dy = mx - tx, my - ty
    odom_x = c * dx + s * dy
    odom_y = -s * dx + c * dy
    classes = np.where(values >= 50, 2.0, np.where(values >= 0, 1.0, 0.0))  # unknown, free, occupied
    if only_occupied:
        classes = np.ma.masked_less(classes, 2.0)
    ax.pcolormesh(odom_x, odom_y, classes, cmap=ListedColormap(colors), vmin=-0.5, vmax=2.5,
                  shading="flat", rasterized=True)


def draw_obstacles(ax, summary: dict) -> None:
    """Static obstacles are violet, obstacles created in flight are orange."""
    for obstacle in summary.get("obstacles", []):
        sx, sy, _ = obstacle["size"]
        dynamic = obstacle.get("trigger") == "progress"
        ax.add_patch(Rectangle((obstacle["x"] - sx / 2, obstacle["y"] - sy / 2), sx, sy,
                               fill=False, edgecolor=SERIES[1] if dynamic else VIOLET, linewidth=2.4,
                               label="динамічна перешкода" if dynamic else "статична перешкода", zorder=6))


def draw_waypoints(ax, route: dict) -> None:
    start = route["start"]
    ax.plot(*start, marker="s", markersize=9, color=TEXT, zorder=7, linestyle="none",
            markeredgecolor="white", label="старт (x0, y0)")
    for i, (x, y) in enumerate(route["targets"]):
        ax.plot(x, y, marker="o", markersize=9, color=SERIES[2], markeredgecolor="white",
                zorder=7, linestyle="none", label="контрольні точки" if i == 0 else None)
        ax.annotate(f"P{i + 1}", (x, y), xytext=(6, 6), textcoords="offset points",
                    fontsize=10, fontweight="bold", color=TEXT, zorder=8)


def flown_track(run: dict):
    rows = [r for r in run["telemetry"] if r["state"] in AIRBORNE]
    return np.array([r["x"] for r in rows]), np.array([r["y"] for r in rows])


def last_plan_id(run: dict) -> int:
    return max((p["plan_id"] for p in run["plans"]), default=0)


def figure_mission_map(run: dict, name: str) -> None:
    fig, ax = plt.subplots(figsize=(9.0, 5.8))
    grid = load_map(run, last_plan_id(run))
    if grid is not None:
        draw_map(ax, grid)
    initial_done = replan_done = False
    for plan in run["plans"]:
        pts = np.array(plan["summary"]["points"])
        if plan["replan"]:
            ax.plot(pts[:, 0], pts[:, 1], color=SERIES[1], linewidth=2, linestyle="--", zorder=4,
                    label=None if replan_done else "маршрут після перепланування")
            replan_done = True
        else:
            ax.plot(pts[:, 0], pts[:, 1], color=SERIES[0], linewidth=2, linestyle="--", zorder=4,
                    label=None if initial_done else "запланований маршрут")
            initial_done = True
    xs, ys = flown_track(run)
    ax.plot(xs, ys, color=TEXT, linewidth=1.4, zorder=5, label="фактична траєкторія")
    draw_obstacles(ax, run["summary"])
    draw_waypoints(ax, run["route"])
    s = run["summary"]
    ax.set_title(f"{SCENARIO_NAMES.get(s['scenario'], s['scenario'])}, відступ {comma(s['safety_margin'])} м")
    ax.set_xlabel("x, м (система odom)")
    ax.set_ylabel("y, м")
    ax.set_aspect("equal")
    ax.set_xlim(-1.8, 10.6)
    ax.set_ylim(-1.6, 7.6)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=3, fontsize=9)
    save(fig, name)
    plt.close(fig)


def draw_leg_plans(ax, run: dict, leg: int, title: str, xlim, ylim) -> None:
    """All plans of one leg on its last map, the flown track and the obstacles."""
    plans = [p for p in run["plans"] if p["leg"] == leg]
    grid = load_map(run, plans[-1]["plan_id"])
    if grid is not None:
        draw_map(ax, grid)
    for i, plan in enumerate(plans):
        pts = np.array(plan["summary"]["points"])
        final = i == len(plans) - 1
        if i == 0:
            ax.plot(pts[:, 0], pts[:, 1], color=SERIES[0], linewidth=2, linestyle="--",
                    label="початковий план", zorder=4)
            continue
        ax.plot(pts[:, 0], pts[:, 1], color=SERIES[2] if final else SERIES[3], linewidth=2 if final else 1.4,
                linestyle="-" if final else "--", zorder=4,
                label="остаточний план" if final else "проміжні плани")
        ax.plot(pts[0, 0], pts[0, 1], marker="o", markersize=6, markeredgecolor="white", zorder=6,
                color=SERIES[2] if final else SERIES[3])
    rows = [r for r in run["telemetry"] if r["state"] in AIRBORNE and r["leg"] == leg + 1]
    ax.plot([r["x"] for r in rows], [r["y"] for r in rows], color=TEXT, linewidth=1.4,
            label="фактична траєкторія", zorder=5)
    draw_obstacles(ax, run["summary"])
    draw_waypoints(ax, run["route"])
    ax.set_title(title)
    ax.set_xlabel("x, м")
    ax.set_ylabel("y, м")
    ax.set_aspect("equal")
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)


def figure_replanning(run: dict, name: str) -> None:
    """T4: the leg with the dynamic obstacle and the leg with the static one."""
    fig, (left, right) = plt.subplots(1, 2, figsize=(12.6, 5.0), gridspec_kw={"width_ratios": [5.8, 4.2]})
    draw_leg_plans(left, run, 0, "а) старт → P1: динамічна перешкода", (3.2, 9.0), (-1.3, 2.9))
    draw_leg_plans(right, run, 1, "б) P1 → P2: статична перешкода", (0.6, 4.8), (-0.1, 4.1))
    entries = {}
    for ax in (left, right):
        for handle, label in zip(*ax.get_legend_handles_labels()):
            if label != "контрольні точки":
                entries.setdefault(label, handle)
    fig.legend(entries.values(), entries.keys(), loc="lower center", ncol=4, fontsize=10)
    fig.tight_layout(rect=(0, 0.12, 1, 1))
    save(fig, name)
    plt.close(fig)


def figure_pipeline(run: dict, leg: int = 1) -> None:
    """Four panels without titles: map, safety margin, Dijkstra path, smoothed path."""
    plan = [p for p in run["plans"] if p["leg"] == leg][0]
    grid = load_map(run, plan["plan_id"])
    if grid is None:
        return
    blocked = dilate(grid["values"] >= 50, run["summary"]["safety_margin"] / float(grid["resolution"]))
    zone = dict(grid, values=np.where(blocked, 100, 0))
    raw, smooth = (np.array(plan["summary"][key]) for key in ("raw_points", "points"))
    for step in range(1, 5):
        fig, ax = plt.subplots(figsize=(4.2, 4.2))
        if step > 1:
            draw_map(ax, zone, colors=("#ffffff", "#ffffff", "#f3b6f0"))
        draw_map(ax, grid, colors=("#dbdbdb", "#ffffff", "#262626"), only_occupied=step > 1)
        if step == 3:
            ax.plot(raw[:, 0], raw[:, 1], color=SERIES[1], linewidth=2, marker="o", markersize=4, zorder=4)
        if step == 4:
            ax.plot(smooth[:, 0], smooth[:, 1], color=SERIES[0], linewidth=3, marker="o", markersize=9,
                    markeredgecolor="white", zorder=4)
        for x, y, label in ((*raw[0], f"P{leg}"), (*raw[-1], f"P{leg + 1}")):
            ax.plot(x, y, marker="o", markersize=11, color=SERIES[2], markeredgecolor="white", zorder=6)
            ax.annotate(label, (x, y), xytext=(0, 11), textcoords="offset points", ha="center",
                        fontsize=14, fontweight="bold", zorder=7)
        ax.set_aspect("equal")
        ax.set_xlim(0.5, 4.7)
        ax.set_ylim(0.1, 4.3)
        ax.set_xticks([])
        ax.set_yticks([])
        for spine in ax.spines.values():
            spine.set_visible(True)
        save(fig, f"pipeline_{step}.png")
        plt.close(fig)


def figure_timeline(run: dict, name: str) -> None:
    """Commanded horizontal speed and LiDAR distance ahead (separate axes)."""
    rows = [r for r in run["telemetry"] if r["state"] in AIRBORNE]
    if not rows:
        return
    t0 = rows[0]["t"]
    t = np.array([r["t"] - t0 for r in rows])
    speed = np.hypot([r["vx_cmd"] for r in rows], [r["vy_cmd"] for r in rows])
    min_lidar = np.array([r["min_lidar"] for r in rows])
    waiting = np.array([r["state"] == "WAITING_FOR_PATH" for r in rows])
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(9, 5.4), sharex=True)
    top.plot(t, speed, color=SERIES[0], linewidth=2)
    top.axhline(run["summary"]["max_speed"], color=TEXT_2, linewidth=1, linestyle=":")
    top.text(t[-1], run["summary"]["max_speed"] + 0.02, f"ліміт {comma(run['summary']['max_speed'])} м/с",
             va="bottom", ha="right", fontsize=9, color=TEXT_2)
    top.set_ylim(-0.03, 0.78)
    top.set_ylabel("команда швидкості, м/с")
    bottom.plot(t, min_lidar, color=SERIES[2], linewidth=2)
    bottom.axhline(0.5, color=TEXT_2, linewidth=1, linestyle=":")
    bottom.text(t[-1], 0.52, "зупинка 0,5 м", va="bottom", ha="right", fontsize=9, color=TEXT_2)
    bottom.set_ylabel("мін. відстань LiDAR, м")
    bottom.set_xlabel("час від зльоту, с (час симуляції)")
    for ax in (top, bottom):
        for start, end in spans(t, waiting):
            ax.axvspan(start, end, color=SERIES[1], alpha=0.25, linewidth=0)
    replans = [p["t"] - t0 for p in run["plans"] if p.get("replan")]
    for i, tt in enumerate(replans):
        for ax in (top, bottom):
            ax.axvline(tt, color=SERIES[3], linewidth=1.2, linestyle="--",
                       label="новий шлях (перепланування)" if i == 0 and ax is top else None)
    for event in run["summary"].get("obstacles", []):
        if event.get("trigger") == "progress":
            tt = event["t"] - t0
            for ax in (top, bottom):
                ax.axvline(tt, color=SERIES[1], linewidth=1.8,
                           label="поява динамічної перешкоди" if ax is top else None)
    top.legend(loc="upper left", bbox_to_anchor=(0.0, 1.0), ncol=2, fontsize=9)
    top.set_title("T4: команда швидкості та мінімальна відстань LiDAR")
    save(fig, name)
    plt.close(fig)


def spans(t, mask):
    result, start = [], None
    for value, flag in zip(t, mask):
        if flag and start is None:
            start = value
        if not flag and start is not None:
            result.append((start, value))
            start = None
    if start is not None:
        result.append((start, t[-1]))
    return result


def figure_waypoint_errors(runs: dict[str, dict], name: str) -> None:
    chosen = [r for r in ("t2_run1", "t3_run1", "t4_run1") if r in runs]
    if not chosen:
        return
    fig, ax = plt.subplots(figsize=(8.5, 4.2))
    width = 0.26
    for i, run_id in enumerate(chosen):
        errors = [wp["error_m"] for wp in runs[run_id]["summary"]["waypoints"]]
        x = np.arange(len(errors)) + (i - (len(chosen) - 1) / 2) * width
        ax.bar(x, errors, width=width - 0.03, color=SERIES[i], zorder=3,
               label=SCENARIO_NAMES[runs[run_id]["summary"]["scenario"]].split(":")[0])
    ax.axhline(0.20, color=TEXT_2, linewidth=1, linestyle=":")
    ax.text(4.45, 0.20, "допуск 0,20 м", va="bottom", ha="right", fontsize=9, color=TEXT_2)
    ax.set_xticks(range(5), [f"P{i + 1}" for i in range(5)])
    ax.set_ylabel("похибка e, м")
    ax.set_ylim(0, 0.24)
    ax.set_title("Похибка досягнення контрольних точок")
    ax.legend(ncol=3, loc="upper left")
    ax.grid(axis="x", visible=False)
    save(fig, name)
    plt.close(fig)


def figure_t5_metrics(runs: dict[str, dict], name: str) -> None:
    metrics = [
        ("planned_length_m", "довжина маршруту, м"),
        ("min_lidar_m", "мін. відстань LiDAR\nу польоті, м"),
        ("replans", "кількість\nперебудов"),
        ("mission_time_s", "час місії, с"),
        ("planning_time_ms_total", "сумарний час\nпланування, мс"),
    ]
    fig, axes = plt.subplots(1, len(metrics), figsize=(14, 3.6))
    margins = [0.7, 0.8, 0.9]
    for i, (base, label) in enumerate((("t3", "T3"), ("t4", "T4"))):
        ids = [f"t5_{base}_m0.7", f"{base}_run1", f"t5_{base}_m0.9"]
        if not all(run_id in runs for run_id in ids):
            continue
        for ax, (key, title) in zip(axes, metrics):
            # an aborted mission has no comparable indicators: leave a gap
            values = [runs[run_id]["summary"][key] if runs[run_id]["summary"]["success"] else math.nan
                      for run_id in ids]
            ax.plot(margins, values, color=SERIES[i], linewidth=2, marker="o", markersize=8,
                    markeredgecolor="white", label=label)
    for ax, (_, title) in zip(axes, metrics):
        ax.set_title(title, fontsize=10)
        ax.set_xticks(margins)
        ax.set_xlabel("відступ d, м")
    axes[0].legend(loc="upper left")
    failed = [f"{label} з відступом {comma(margin)} м" for base, label in (("t3", "T3"), ("t4", "T4"))
              for margin, run_id in zip(margins, (f"t5_{base}_m0.7", f"{base}_run1", f"t5_{base}_m0.9"))
              if not runs[run_id]["summary"]["success"]]
    note = f" (без {', '.join(failed)}: місію не завершено)" if failed else ""
    fig.suptitle("T5: вплив безпечного відступу" + note, fontweight="bold")
    fig.tight_layout()
    save(fig, name)
    plt.close(fig)


def figure_t5_paths(runs: dict[str, dict], base: str, name: str, xlim, ylim, title: str) -> None:
    ids = [(0.7, f"t5_{base}_m0.7"), (0.8, f"{base}_run1"), (0.9, f"t5_{base}_m0.9")]
    ids = [(m, r) for m, r in ids if r in runs]
    if len(ids) < 2:
        return
    fig, ax = plt.subplots(figsize=(8.5, 4.8))
    reference = runs[f"{base}_run1"]
    grid = load_map(reference, last_plan_id(reference))
    if grid is not None:
        draw_map(ax, grid)
    for i, (margin, run_id) in enumerate(ids):
        xs, ys = flown_track(runs[run_id])
        done = runs[run_id]["summary"]["success"]
        ax.plot(xs, ys, color=SERIES[i], linewidth=2, zorder=5 if done else 6,
                label=f"відступ {comma(margin)} м" + ("" if done else " (безпечна посадка)"))
        if not done:
            ax.plot(xs[-1], ys[-1], marker="X", markersize=11, color=SERIES[i], markeredgecolor="white", zorder=8)
    draw_obstacles(ax, reference["summary"])
    draw_waypoints(ax, reference["route"])
    ax.set_title(title)
    ax.set_xlabel("x, м")
    ax.set_ylabel("y, м")
    ax.set_aspect("equal")
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.14), ncol=4, fontsize=9)
    save(fig, name)
    plt.close(fig)


def figure_raw_vs_smoothed(run: dict, name: str) -> None:
    """Dijkstra cell path vs smoothed path for the obstacle leg (T3, leg 2)."""
    plans = [p for p in run["plans"] if p["leg"] == 1]
    if not plans:
        return
    plan = plans[0]
    fig, ax = plt.subplots(figsize=(8, 4.4))
    grid = load_map(run, plan["plan_id"])
    if grid is not None:
        draw_map(ax, grid)
    raw = np.array(plan["summary"]["raw_points"])
    smooth = np.array(plan["summary"]["points"])
    ax.plot(raw[:, 0], raw[:, 1], color=SERIES[1], linewidth=1.5, marker="o", markersize=2.5,
            label=f"шлях Дейкстри по клітинках ({comma(plan['summary']['raw_length_m'], 2)} м)")
    ax.plot(smooth[:, 0], smooth[:, 1], color=SERIES[0], linewidth=2.2, marker="o", markersize=7,
            markeredgecolor="white",
            label=f"після згладжування ({comma(plan['summary']['length_m'], 2)} м, "
                  f"{plan['summary']['smoothing_iterations']} ітерації)")
    draw_obstacles(ax, run["summary"])
    draw_waypoints(ax, run["route"])
    ax.set_title("T3: ділянка P1 → P2, шлях до і після згладжування")
    ax.set_xlabel("x, м")
    ax.set_ylabel("y, м")
    ax.set_aspect("equal")
    ax.set_xlim(0.8, 4.5)
    ax.set_ylim(0.6, 4.3)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.14), ncol=1, fontsize=9)
    save(fig, name)
    plt.close(fig)


def main() -> None:
    runs = load_runs()
    if not runs:
        print("No runs in", RUNS)
        return
    FIGURES.mkdir(parents=True, exist_ok=True)
    build_tables(runs)
    for run_id in ("t2_run1", "t3_run1", "t4_run1"):
        if run_id in runs:
            figure_mission_map(runs[run_id], f"map_{run_id}.png")
    if "t4_run1" in runs:
        figure_replanning(runs["t4_run1"], "t4_replanning.png")
        figure_timeline(runs["t4_run1"], "t4_timeline.png")
        figure_pipeline(runs["t4_run1"])
    if "t3_run1" in runs:
        figure_raw_vs_smoothed(runs["t3_run1"], "t3_smoothing.png")
    figure_waypoint_errors(runs, "waypoint_errors.png")
    figure_t5_metrics(runs, "t5_metrics.png")
    figure_t5_paths(runs, "t3", "t5_paths_t3.png", (0.6, 4.8), (0.7, 4.3),
                    "T5: траєкторії на ділянці P1 → P2 (T3) при різному відступі")
    figure_t5_paths(runs, "t4", "t5_paths_t4.png", (0.6, 9.0), (-1.3, 4.1),
                    "T5: траєкторії на ділянках старт → P1 → P2 (T4) при різному відступі")
    print(f"{len(runs)} runs -> {TABLES.relative_to(ROOT)}, {FIGURES.relative_to(ROOT)}")
    for run in runs.values():
        s = run["summary"]
        print(f"  {run['id']:14s} {s['result']:10s} margin={s['safety_margin']} "
              f"len={s['planned_length_m']} t={s['mission_time_s']} replans={s['replans']} "
              f"err={s['waypoint_error_mean_m']} lidar={s['min_lidar_m']}")


if __name__ == "__main__":
    main()
