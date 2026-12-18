"""Diagrams for the explanatory note: system structure, ROS 2 data flow and
mission state machine.  python analysis/diagrams.py"""
from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch  # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "results" / "figures"
TEXT = "#191919"
EDGE = "#4d4d4d"
FILL = {
    "sim": "#e8f1fc",      # simulator / ArduPilot (blue tint)
    "ros": "#fdeee5",      # third-party ROS 2 nodes (orange tint)
    "own": "#e2f6f1",      # own nodes (aqua tint)
    "core": "#ffffff",
    "state": "#ffffff",
    "warn": "#fdecec",
}
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9, "savefig.dpi": 200,
                     "savefig.bbox": "tight"})


def box(ax, x, y, w, h, text, kind="own", bold=False, size=9, style="round,pad=0.02,rounding_size=0.08"):
    ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle=style,
                                facecolor=FILL[kind], edgecolor=EDGE, linewidth=1.2))
    ax.text(x, y, text, ha="center", va="center", fontsize=size, color=TEXT,
            fontweight="bold" if bold else "normal", wrap=True)
    return (x, y, w, h)


def arrow(ax, p, q, text="", rad=0.0, offset=(0, 0), both=False, color=EDGE, size=7.5, ls="-"):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="<|-|>" if both else "-|>", mutation_scale=11,
                                 color=color, linewidth=1.1, connectionstyle=f"arc3,rad={rad}",
                                 linestyle=ls))
    if text:
        mx, my = (p[0] + q[0]) / 2 + offset[0], (p[1] + q[1]) / 2 + offset[1]
        ax.text(mx, my, text, ha="center", va="center", fontsize=size, color=TEXT,
                bbox=dict(facecolor="white", edgecolor="none", pad=1.0, alpha=0.9))


def side(b, where):
    x, y, w, h = b
    return {"l": (x - w / 2, y), "r": (x + w / 2, y), "t": (x, y + h / 2), "b": (x, y - h / 2)}[where]


def canvas(w, h):
    fig, ax = plt.subplots(figsize=(w, h))
    ax.set_xlim(0, w)
    ax.set_ylim(0, h)
    ax.axis("off")
    return fig, ax


def structure():
    fig, ax = canvas(11, 7.2)
    ax.text(5.5, 7.0, "Структурна схема системи", ha="center", fontsize=12, fontweight="bold")
    # simulator layer
    ax.add_patch(FancyBboxPatch((0.2, 0.25), 3.3, 6.3, boxstyle="round,pad=0.02", facecolor="#f5f9fe",
                                edgecolor="#9dc8f7", linewidth=1))
    ax.text(1.85, 6.35, "Docker-контейнер: симуляція", ha="center", fontsize=8.5, color="#1b64be")
    gz = box(ax, 1.85, 5.4, 2.8, 1.1, "Gazebo Harmonic\nсвіт maze.sdf\nмодель iris + 2D LiDAR", "sim")
    ap = box(ax, 1.85, 3.6, 2.8, 1.1, "ArduPilot SITL (Copter)\nEKF3, режими GUIDED / LAND", "sim")
    dds = box(ax, 1.85, 1.9, 2.8, 0.8, "Micro XRCE-DDS агент", "sim")
    bridge = box(ax, 1.85, 0.85, 2.8, 0.7, "міст ros_gz_bridge", "sim")
    arrow(ax, side(gz, "b"), side(ap, "t"), "фізика, датчики\n(JSON SITL)", both=True, offset=(0.0, 0))
    arrow(ax, side(ap, "b"), side(dds, "t"), both=True)
    # ROS layer
    ax.add_patch(FancyBboxPatch((3.9, 0.25), 6.9, 6.3, boxstyle="round,pad=0.02", facecolor="#fbfbfb",
                                edgecolor="#c9c9c9", linewidth=1))
    ax.text(7.35, 6.35, "ROS 2 Humble", ha="center", fontsize=8.5, color=TEXT_2)
    slam = box(ax, 5.3, 5.4, 2.3, 0.9, "slam_toolbox\n(online async)", "ros")
    planner = box(ax, 8.9, 5.4, 3.2, 1.1, "planner_node\nДейкстра (8 сусідів, h = 0)\nвідступ, згладжування", "own", bold=False)
    mission = box(ax, 8.9, 3.2, 3.2, 1.5, "mission_node\nстан-машина місії\nMissionManager, PathFollower\nSafetyMonitor, метрики", "own")
    spawner = box(ax, 5.3, 1.3, 2.3, 0.9, "obstacle_spawner\n_node", "own")
    logs = box(ax, 8.9, 1.0, 3.2, 0.8, "results/runs/<run_id>\nжурнали, телеметрія, карти", "core")
    arrow(ax, side(bridge, "r"), side(slam, "l"), rad=-0.25)
    ax.text(4.05, 4.15, "/scan, /odometry,\nTF", fontsize=7.5, ha="left", color=TEXT,
            bbox=dict(facecolor="white", edgecolor="none", pad=1.0))
    arrow(ax, side(slam, "r"), side(planner, "l"), "/map, TF map→odom", offset=(0, 0.22))
    arrow(ax, side(planner, "b"), side(mission, "t"), "шлях, події\nблокування", offset=(-0.85, 0), rad=0.0)
    arrow(ax, (9.9, 3.95), (9.9, 4.85), "ціль, запит\nперепланування", offset=(0.95, 0))
    arrow(ax, side(dds, "r"), side(mission, "l"), "/ap/v1/status, cmd_vel,\nсервіси arm/mode/takeoff", both=True,
          offset=(0.3, 0.45), rad=0.12)
    arrow(ax, side(mission, "b"), side(logs, "t"))
    arrow(ax, (7.3, 2.75), side(spawner, "r"), "стан місії", offset=(0.1, 0.25))
    arrow(ax, side(spawner, "l"), (3.25, 1.3), color="#f47230")
    ax.text(5.3, 0.55, "gz service /world/maze/create", fontsize=7.5, ha="center", color=TEXT)
    fig.savefig(OUT / "diagram_structure.png")
    plt.close(fig)


TEXT_2 = "#666666"


def ros_graph():
    fig, ax = canvas(12.0, 7.6)
    ax.text(5.75, 7.4, "Обмін даними між вузлами ROS 2", ha="center", fontsize=12, fontweight="bold")
    bridge = box(ax, 1.6, 5.6, 2.6, 1.0, "ros_gz_bridge\n(Gazebo)", "sim")
    ap = box(ax, 1.6, 2.2, 2.6, 1.2, "ArduPilot\n(DDS, /ap/v1/*)", "sim")
    slam = box(ax, 5.4, 6.4, 2.4, 0.8, "slam_toolbox", "ros")
    planner = box(ax, 9.6, 5.6, 2.8, 1.0, "planner_node", "own", bold=True)
    mission = box(ax, 5.4, 3.3, 2.8, 1.0, "mission_node", "own", bold=True)
    spawner = box(ax, 9.6, 1.1, 2.8, 0.9, "obstacle_spawner_node", "own", bold=True)
    arrow(ax, side(bridge, "r"), side(slam, "l"))
    ax.text(2.2, 6.75, "/scan  LaserScan\n/tf  odom→base_link", fontsize=7.5, ha="center", color=TEXT)
    arrow(ax, side(slam, "r"), side(planner, "t"), "/map  OccupancyGrid\n/tf  map→odom", rad=-0.3, offset=(0.55, 0.45))
    arrow(ax, (2.9, 5.45), (8.2, 5.45), "/scan, /odometry", offset=(0.4, -0.2))
    arrow(ax, (2.9, 5.25), (5.0, 3.8), "/odometry  Odometry\n/scan  LaserScan", offset=(-0.35, 0.05))
    arrow(ax, (6.8, 3.55), (8.6, 5.1), "/coursework/goal\n/coursework/replan_request", offset=(-0.45, 0.35))
    arrow(ax, (9.5, 5.1), (6.8, 3.25), "/coursework/planner_event\n(plan, blocked, plan_failed)\n/coursework/planner_status",
          offset=(1.25, -0.35))
    box(ax, 10.85, 2.95, 1.25, 0.75, "RViz2\n(+ /map, /scan)", "ros")
    arrow(ax, (10.75, 5.1), (10.75, 3.35))
    ax.text(10.82, 4.5, "/planned_path\n/coursework/\ninflated_map", fontsize=7, ha="left", color=TEXT)
    arrow(ax, (6.8, 3.0), (10.2, 3.0))
    ax.text(8.45, 2.72, "/executed_path, /drone_pose_rviz", fontsize=7.5, ha="center", color=TEXT)
    arrow(ax, (4.0, 3.45), (2.9, 2.6))
    ax.text(3.0, 3.25, "/ap/v1/cmd_vel  TwistStamped", fontsize=7.5, ha="right", color=TEXT)
    arrow(ax, (2.9, 2.3), (4.0, 3.15))
    ax.text(3.55, 2.45, "/ap/v1/status", fontsize=7.5, ha="left", color=TEXT)
    arrow(ax, (4.0, 2.95), (2.9, 1.75), ls="--")
    ax.text(3.0, 1.05, "сервіси: prearm_check, mode_switch,\narm_motors, experimental/takeoff",
            fontsize=7.5, color=TEXT, ha="left")
    arrow(ax, (6.5, 2.8), (8.6, 1.4), "/coursework/mission_status", offset=(-0.2, -0.3))
    arrow(ax, (8.2, 1.0), (6.0, 2.8), "/coursework/obstacle_event", offset=(-0.75, -0.35))
    ax.text(0.2, 0.15, "Суцільні стрілки - теми, пунктир - виклики сервісів. JSON-повідомлення std_msgs/String "
                       "мають поля goal_id, leg, тип події.", fontsize=7.5, color=TEXT_2)
    fig.savefig(OUT / "diagram_ros_graph.png")
    plt.close(fig)


def state_machine():
    fig, ax = canvas(11.5, 8.4)
    ax.text(5.75, 8.2, "Діаграма станів місії (mission_node)", ha="center", fontsize=12, fontweight="bold")
    w, h = 2.45, 0.62
    s = {}
    col1 = [("WAITING_FOR_SYSTEM", 7.4), ("PREARM_CHECK", 6.4), ("SETTING_GUIDED", 5.4), ("ARMING", 4.4),
            ("TAKING_OFF", 3.4), ("CLIMBING", 2.4)]
    for name, y in col1:
        s[name] = box(ax, 1.6, y, w, h, name, "state", size=8.3)
    s["REQUESTING_PATH"] = box(ax, 5.0, 2.4, w, h, "REQUESTING_PATH", "state", size=8.3)
    s["FOLLOWING_PATH"] = box(ax, 5.0, 4.4, w, h, "FOLLOWING_PATH", "state", size=8.3)
    s["WAITING_FOR_PATH"] = box(ax, 8.6, 4.4, w, h, "WAITING_FOR_PATH", "state", size=8.3)
    s["WAYPOINT_HOLD"] = box(ax, 5.0, 6.4, w, h, "WAYPOINT_HOLD", "state", size=8.3)
    s["LANDING"] = box(ax, 8.6, 6.4, w, h, "LANDING", "state", size=8.3)
    s["WAITING_FOR_LANDING"] = box(ax, 8.6, 7.4, w, h, "WAITING_FOR_LANDING", "state", size=8.3)
    s["EMERGENCY_LANDING"] = box(ax, 8.6, 2.4, w, h, "EMERGENCY_LANDING", "warn", size=8.3)
    s["FINISHED"] = box(ax, 10.6, 8.0, 1.5, 0.5, "FINISHED", "own", size=8.3)
    s["ERROR"] = box(ax, 10.6, 1.0, 1.5, 0.5, "ERROR", "warn", size=8.3)
    labels = ["усі дані є,\nстарт (x0, y0)", "pre-arm OK", "GUIDED", "armed", "takeoff OK"]
    for (a, _), (b, _), label in zip(col1, col1[1:], labels):
        arrow(ax, side(s[a], "b"), side(s[b], "t"), label, offset=(0.95, 0), size=7)
    arrow(ax, side(s["CLIMBING"], "r"), side(s["REQUESTING_PATH"], "l"), "висота ≥ 90 %,\nзавис 3 с", offset=(0, -0.55), size=7)
    arrow(ax, side(s["REQUESTING_PATH"], "t"), side(s["FOLLOWING_PATH"], "b"), "отримано шлях", offset=(-0.7, 0), size=7)
    arrow(ax, (6.22, 4.55), (7.38, 4.55), "шлях заблоковано /\nLiDAR < 0,5 м", offset=(0, 0.42), size=7)
    arrow(ax, (7.38, 4.25), (6.22, 4.25), "новий шлях", offset=(0, -0.25), size=7)
    arrow(ax, side(s["FOLLOWING_PATH"], "t"), side(s["WAYPOINT_HOLD"], "b"), "e ≤ 0,20 м", offset=(-0.6, 0), size=7)
    arrow(ax, (3.78, 6.25), (3.78, 2.55), "", rad=0.12)
    ax.text(3.33, 5.2, "наступна\nточка", fontsize=7, color=TEXT, ha="center",
            bbox=dict(facecolor="white", edgecolor="none", pad=1))
    arrow(ax, side(s["WAYPOINT_HOLD"], "r"), side(s["LANDING"], "l"), "остання точка", offset=(0, 0.2), size=7)
    arrow(ax, side(s["LANDING"], "t"), side(s["WAITING_FOR_LANDING"], "b"), "LAND", offset=(0.35, 0), size=7)
    arrow(ax, side(s["WAITING_FOR_LANDING"], "r"), side(s["FINISHED"], "b"), "", rad=0.2)
    ax.text(10.55, 7.45, "посадка", fontsize=7)
    arrow(ax, (8.6, 4.09), (8.6, 2.71), "немає шляху 20 с", offset=(0.75, 0), size=7, color="#dc3c3d")
    arrow(ax, (6.22, 2.4), (7.38, 2.4), "", color="#dc3c3d")
    ax.text(6.8, 1.85, "тайм-аут, застарілі дані,\nLiDAR < 0,3 м, немає шляху", fontsize=7, ha="center",
            color="#a42121")
    arrow(ax, (9.85, 2.6), (10.0, 7.2), "", rad=0.35, color="#dc3c3d")
    ax.text(10.95, 4.9, "LAND", fontsize=7, color="#a42121")
    arrow(ax, (1.6, 2.09), (9.85, 1.0), "", rad=0.15, color="#dc3c3d", ls="--")
    ax.text(4.2, 0.65, "помилка до зльоту або неочікуване роззброєння", fontsize=7, color="#a42121")
    ax.text(0.2, 0.15, "Червоні переходи перевіряються в кожному стані польоту (SafetyMonitor).",
            fontsize=7.5, color=TEXT_2)
    fig.savefig(OUT / "diagram_states.png")
    plt.close(fig)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    structure()
    ros_graph()
    state_machine()
    print("diagrams ->", OUT)
