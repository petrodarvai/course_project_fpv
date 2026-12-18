"""Planner node: builds a safe path to the current waypoint on the SLAM map.

Inputs:  /map (slam_toolbox), /scan, /odometry, TF map->odom and map->base_scan,
         /coursework/goal and /coursework/replan_request from the mission node.
Outputs: /planned_path (nav_msgs/Path in the odom frame, transient local, for RViz2),
         /coursework/inflated_map (C-space: obstacles inflated by the margin, RViz2),
         /coursework/planner_event (plan / blocked / plan_failed, JSON),
         /coursework/planner_status (readiness, JSON).

Every ``block_check_period`` the rest of the active path is checked against
the SLAM map with fresh LiDAR hits laid on top. When it crosses an inflated
obstacle the node announces ``blocked`` (the mission node stops the drone)
and immediately plans a new path from the current position (FR-9).
"""
from __future__ import annotations

import time
from typing import List, Optional

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from ..core.geometry import Point2D, closest_point_on_segment, distance
from ..core.grid_map import CostGrid, GridMap
from ..core.lidar import scan_to_points
from ..core.planning import create_planner
from ..core.route_planner import RoutePlan, RoutePlanner
from ..core.transform2d import Transform2D
from ..run_logger import RunLogger
from . import topics
from .conversions import (
    costmap_msg,
    grid_from_msg,
    json_msg,
    parse_json_msg,
    path_msg,
    position_from_odometry,
    scan_from_msg,
    transform2d_from_msg,
)


class PlannerNode(Node):
    def __init__(self) -> None:
        super().__init__("planner_node")
        self.algorithm = self.declare_parameter("algorithm", "D").value
        self.safety_margin = float(self.declare_parameter("safety_margin", 0.8).value)
        self.smoothing_mode = self.declare_parameter("smoothing_mode", "until_converged").value
        unknown_cost = float(self.declare_parameter("unknown_cost", 2.0).value)
        self.occupied_threshold = int(self.declare_parameter("occupied_threshold", 50).value)
        escape_radius = float(self.declare_parameter("escape_radius", 1.0).value)
        self.overlay_range = float(self.declare_parameter("scan_overlay_range", 4.0).value)
        self.overlay_wall_gap = float(self.declare_parameter("overlay_wall_gap", 0.15).value)
        # The block check uses a slightly smaller margin than planning, so map
        # noise at the edge of the inflated zone does not trigger replanning.
        self.block_hysteresis = float(self.declare_parameter("block_check_hysteresis", 0.15).value)
        check_period = float(self.declare_parameter("block_check_period", 0.25).value)
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.path_z = float(self.declare_parameter("visual_path_z", 2.0).value)
        results_dir = self.declare_parameter("results_dir", "results/runs").value
        run_id = self.declare_parameter("run_id", "manual").value

        search = create_planner(self.algorithm)
        self.route_planner = RoutePlanner(
            search, self.safety_margin, self.smoothing_mode, unknown_cost, escape_radius
        )
        self.run_log = RunLogger(results_dir, run_id, "planner")

        self.grid: Optional[GridMap] = None
        self.base_costs: Optional[CostGrid] = None
        self.check_costs: Optional[CostGrid] = None
        self.scan: Optional[LaserScan] = None
        self.odometry: Optional[Odometry] = None
        self.goal: Optional[dict] = None
        self.path_odom: List[Point2D] = []
        self.progress = 0
        self.plan_id = 0
        self.last_failure_at: Optional[float] = None
        self.map_updates = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        events_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, topics.MAP, self.on_map, map_qos)
        self.create_subscription(LaserScan, topics.SCAN, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, topics.ODOMETRY, self.on_odometry, 10)
        self.create_subscription(String, topics.GOAL, self.on_goal, events_qos)
        self.create_subscription(String, topics.REPLAN_REQUEST, self.on_replan_request, events_qos)
        visual_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.path_pub = self.create_publisher(Path, topics.PLANNED_PATH, visual_qos)
        self.costmap_pub = self.create_publisher(OccupancyGrid, topics.INFLATED_MAP, visual_qos)
        self.event_pub = self.create_publisher(String, topics.PLANNER_EVENT, events_qos)
        self.status_pub = self.create_publisher(String, topics.PLANNER_STATUS, 10)

        self.create_timer(check_period, self.check_active_path)
        self.create_timer(1.0, self.publish_status)
        self.create_timer(1.0, self.publish_costmap)
        self.get_logger().info(
            f"Planner ready: {search.describe()}, margin={self.safety_margin} m, "
            f"smoothing={self.smoothing_mode}"
        )
        self.log_event("config", f"{search.describe()} margin={self.safety_margin} "
                                 f"smoothing={self.smoothing_mode}")

    # ------------------------------------------------------------------ #
    # Callbacks
    # ------------------------------------------------------------------ #
    def now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def log_event(self, kind: str, message: str) -> None:
        self.run_log.event(self.now(), kind, message)

    def on_map(self, message: OccupancyGrid) -> None:
        try:
            self.grid = grid_from_msg(message, self.occupied_threshold)
        except ValueError as error:
            self.get_logger().warning(f"Bad map ignored: {error}")
            return
        self.base_costs = None  # inflate lazily
        self.check_costs = None
        self.map_updates += 1

    def publish_costmap(self) -> None:
        if self.costmap_pub.get_subscription_count() == 0:
            return
        costs = self.current_costs()
        if costs is not None:
            self.costmap_pub.publish(
                costmap_msg(costs, self.map_frame, self.get_clock().now().to_msg())
            )

    def on_scan(self, message: LaserScan) -> None:
        self.scan = message

    def on_odometry(self, message: Odometry) -> None:
        self.odometry = message

    def on_goal(self, message: String) -> None:
        content = parse_json_msg(message)
        if content is None or not {"goal_id", "leg", "x", "y"} <= set(content):
            self.get_logger().warning(f"Bad goal ignored: {message.data}")
            return
        self.goal = content
        self.path_odom = []
        self.progress = 0
        self.log_event("goal", message.data)
        self.plan(trigger="new_goal", replan=False)

    def on_replan_request(self, message: String) -> None:
        content = parse_json_msg(message) or {}
        if self.goal is None:
            return
        self.path_odom = []
        self.plan(trigger=str(content.get("reason", "request")), replan=True)

    # ------------------------------------------------------------------ #
    # Frames
    # ------------------------------------------------------------------ #
    def lookup(self, target: str, source: str) -> Optional[Transform2D]:
        try:
            transform = self.tf_buffer.lookup_transform(target, source, Time())
        except TransformException:
            return None
        return transform2d_from_msg(transform)

    def current_costs(self, for_check: bool = False) -> Optional[CostGrid]:
        """SLAM map inflated by the margin plus fresh LiDAR hits."""
        if self.grid is None:
            return None
        if for_check:
            if self.check_costs is None:
                margin = max(0.0, self.safety_margin - self.block_hysteresis)
                self.check_costs = CostGrid.from_map(
                    self.grid, margin, self.route_planner.unknown_cost
                )
            base = self.check_costs
        else:
            if self.base_costs is None:
                self.base_costs = self.route_planner.cost_grid(self.grid)
            base = self.base_costs
        if self.scan is None:
            return base
        sensor = self.lookup(self.map_frame, self.scan.header.frame_id or "base_scan")
        if sensor is None:
            return base
        hits = scan_to_points(
            scan_from_msg(self.scan), Point2D(sensor.x, sensor.y), sensor.yaw, self.overlay_range
        )
        return base.with_obstacle_points(hits, self.overlay_wall_gap)

    # ------------------------------------------------------------------ #
    # Planning
    # ------------------------------------------------------------------ #
    def plan(self, trigger: str, replan: bool) -> Optional[RoutePlan]:
        if self.goal is None:
            return None
        started = time.perf_counter()
        map_from_odom = self.lookup(self.map_frame, self.odom_frame)
        if self.grid is None or self.odometry is None or map_from_odom is None:
            self.publish_failure("data_not_ready", trigger, replan)
            return None
        costs = self.current_costs()
        start_odom = position_from_odometry(self.odometry)
        goal_odom = Point2D(float(self.goal["x"]), float(self.goal["y"]))
        start_map = map_from_odom.apply(start_odom)
        goal_map = map_from_odom.apply(goal_odom)
        plan = self.route_planner.plan(self.grid, start_map, goal_map, cost_grid=costs)
        if not plan.success:
            self.publish_failure(plan.reason, trigger, replan, plan)
            return plan

        odom_from_map = map_from_odom.inverse()
        self.path_odom = [odom_from_map.apply(p) for p in plan.points]
        self.progress = 0
        self.plan_id += 1
        self.last_failure_at = None
        self.path_pub.publish(
            path_msg(self.path_odom, self.odom_frame, self.get_clock().now().to_msg(), self.path_z)
        )
        summary = plan.summary()
        summary["planning_time_ms"] = round((time.perf_counter() - started) * 1000.0, 2)
        summary["points"] = [[round(p.x, 3), round(p.y, 3)] for p in self.path_odom]
        summary["raw_points"] = [
            [round(q.x, 3), round(q.y, 3)] for q in (odom_from_map.apply(p) for p in plan.raw_points)
        ]
        event = {
            "type": "plan",
            "plan_id": self.plan_id,
            "goal_id": self.goal["goal_id"],
            "leg": self.goal["leg"],
            "replan": replan,
            "trigger": trigger,
            "t": round(self.now(), 3),
            "map_to_odom": [map_from_odom.x, map_from_odom.y, map_from_odom.yaw],
            "summary": summary,
        }
        self.event_pub.publish(json_msg(event))
        self.run_log.plan(event)
        self.run_log.map_snapshot(
            f"plan_{self.plan_id:02d}",
            costs.grid.values,
            costs.grid.resolution,
            costs.grid.origin_x,
            costs.grid.origin_y,
            (map_from_odom.x, map_from_odom.y, map_from_odom.yaw),
        )
        self.get_logger().info(
            f"Plan {self.plan_id} leg {self.goal['leg'] + 1} ({trigger}): "
            f"{plan.length:.2f} m, {len(plan.points)} vertices, "
            f"{plan.expanded_cells} cells, {summary['planning_time_ms']:.0f} ms"
        )
        self.log_event("plan", f"id={self.plan_id} leg={self.goal['leg'] + 1} trigger={trigger} "
                               f"length={plan.length:.3f} expanded={plan.expanded_cells}")
        return plan

    def publish_failure(
        self, reason: str, trigger: str, replan: bool, plan: Optional[RoutePlan] = None
    ) -> None:
        self.path_odom = []
        self.last_failure_at = self.now()
        event = {
            "type": "plan_failed",
            "goal_id": self.goal["goal_id"] if self.goal else None,
            "leg": self.goal["leg"] if self.goal else None,
            "replan": replan,
            "trigger": trigger,
            "reason": reason,
            "t": round(self.now(), 3),
            "summary": plan.summary() if plan is not None else None,
        }
        self.event_pub.publish(json_msg(event))
        self.run_log.plan(event)
        self.get_logger().warning(f"Planning failed ({trigger}): {reason}")
        self.log_event("plan_failed", f"trigger={trigger} reason={reason}")

    def update_progress(self, position: Point2D) -> None:
        """Index of the path segment the drone is on (never decreases)."""
        best_index, best_distance = self.progress, float("inf")
        for index in range(self.progress, len(self.path_odom) - 1):
            projection, _ = closest_point_on_segment(
                position, self.path_odom[index], self.path_odom[index + 1]
            )
            gap = distance(position, projection)
            if gap < best_distance - 1e-6:
                best_index, best_distance = index, gap
        self.progress = best_index

    def check_active_path(self) -> None:
        if self.goal is None or self.odometry is None:
            return
        if not self.path_odom:
            # retry after a failure once per second until the mission gives up
            if self.last_failure_at is not None and self.now() - self.last_failure_at >= 1.0:
                self.plan(trigger="retry", replan=True)
            return
        map_from_odom = self.lookup(self.map_frame, self.odom_frame)
        costs = self.current_costs(for_check=True)
        if map_from_odom is None or costs is None:
            return
        position = position_from_odometry(self.odometry)
        self.update_progress(position)
        remaining = [map_from_odom.apply(p) for p in self.path_odom[self.progress + 1:]]
        if self.route_planner.is_blocked(costs, map_from_odom.apply(position), remaining):
            event = {
                "type": "blocked",
                "goal_id": self.goal["goal_id"],
                "leg": self.goal["leg"],
                "t": round(self.now(), 3),
                "position": [round(position.x, 3), round(position.y, 3)],
            }
            self.event_pub.publish(json_msg(event))
            self.run_log.plan(event)
            self.get_logger().warning("Active path is blocked by a new obstacle, replanning")
            self.log_event("blocked", f"at ({position.x:.2f}, {position.y:.2f})")
            self.path_odom = []
            self.plan(trigger="blocked", replan=True)

    def publish_status(self) -> None:
        status = {
            "map": self.grid is not None,
            "map_updates": self.map_updates,
            "tf": self.lookup(self.map_frame, self.odom_frame) is not None,
            "odometry": self.odometry is not None,
            "scan": self.scan is not None,
        }
        status["ready"] = all((status["map"], status["tf"], status["odometry"], status["scan"]))
        self.status_pub.publish(json_msg(status))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():  # otherwise a message arrived while rclpy was shutting down
            raise
    finally:
        node.run_log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
