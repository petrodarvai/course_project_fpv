"""Mission node: drives the drone through the route of the variant.

Responsibilities are split between collaborating classes:

* state handlers (``handlers/``)  - what to do in every mission state;
* ``MissionManager``               - waypoints and target switching;
* ``PathFollower``                 - velocity commands along the path;
* ``SafetyMonitor``                - data freshness, LiDAR distances, time-outs;
* ``MissionMetrics`` / ``RunLogger`` - indicators and logs.

This class only owns the ROS interfaces and the shared state.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, fields
from typing import List, Optional

import rclpy
from ament_index_python.packages import get_package_share_directory
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from ...core.config_loader import load_route, validate_variant_parameters
from ...core.geometry import Point2D, distance
from ...core.lidar import Scan, min_valid_range, sector_clearance
from ...core.metrics import MissionMetrics
from ...core.mission_manager import MissionManager
from ...core.path_follower import FollowerConfig, PathFollower
from ...core.safety_monitor import ObstacleLevel, SafetyConfig, SafetyMonitor
from ...core.trajectory import TrackRecorder
from ...run_logger import RunLogger, append_experiment
from .. import topics
from ..conversions import (
    json_msg,
    parse_json_msg,
    path_msg_3d,
    points_from_lists,
    pose_from_odometry,
    position_from_odometry,
    scan_from_msg,
    yaw_from_odometry,
)
from .flight_state import AIRBORNE_STATES, TERMINAL_STATES, FlightState

LANDING_STATES = {
    FlightState.TAKING_OFF, FlightState.LANDING,
    FlightState.EMERGENCY_LANDING, FlightState.WAITING_FOR_LANDING,
}
from .handlers import HANDLERS


@dataclass
class MissionParams:
    routes_file: str = ""
    route: str = "R07"
    takeoff_altitude: float = 2.0
    hover_before_mission: float = 3.0
    max_speed: float = 0.6
    min_speed: float = 0.1
    approach_gain: float = 0.8
    lookahead: float = 0.5
    turn_angle_deg: float = 30.0
    turn_speed: float = 0.25
    turn_gain: float = 0.6
    waypoint_tolerance: float = 0.20
    waypoint_hold: float = 1.0
    altitude_gain: float = 0.8
    max_vertical_speed: float = 0.4
    control_rate: float = 10.0
    odometry_timeout: float = 1.0
    scan_timeout: float = 1.0
    map_timeout: float = 60.0
    prearm_timeout: float = 180.0
    takeoff_timeout: float = 60.0
    leg_timeout: float = 150.0
    mission_timeout: float = 900.0
    replan_timeout: float = 20.0
    stop_distance: float = 0.5
    critical_distance: float = 0.3
    sector_half_width_deg: float = 30.0
    safety_margin: float = 0.8
    results_dir: str = "results/runs"
    run_id: str = "manual"
    scenario: str = "t2_no_obstacle"


class MissionNode(Node):
    GUIDED_MODE = 4
    LAND_MODE = 9

    def __init__(self) -> None:
        super().__init__("mission_node")
        self.params = self._load_params()
        validate_variant_parameters(
            self.params.safety_margin, self.params.max_speed, self.params.waypoint_tolerance
        )
        routes_file = self.params.routes_file or os.path.join(
            get_package_share_directory("fpv_coursework"), "config", "routes.yaml"
        )
        offsets = load_route(routes_file, self.params.route)

        self.mission = MissionManager(offsets, self.params.waypoint_tolerance)
        self.follower = PathFollower(
            FollowerConfig(
                max_speed=self.params.max_speed,
                min_speed=self.params.min_speed,
                approach_gain=self.params.approach_gain,
                lookahead=self.params.lookahead,
                turn_angle_deg=self.params.turn_angle_deg,
                turn_speed=self.params.turn_speed,
                turn_gain=self.params.turn_gain,
                tolerance=self.params.waypoint_tolerance,
            )
        )
        self.safety = SafetyMonitor(
            SafetyConfig(
                odometry_timeout=self.params.odometry_timeout,
                scan_timeout=self.params.scan_timeout,
                map_timeout=self.params.map_timeout,
                takeoff_timeout=self.params.takeoff_timeout,
                leg_timeout=self.params.leg_timeout,
                mission_timeout=self.params.mission_timeout,
                replan_timeout=self.params.replan_timeout,
                stop_distance=self.params.stop_distance,
                critical_distance=self.params.critical_distance,
                sector_half_width_deg=self.params.sector_half_width_deg,
            )
        )
        self.metrics = MissionMetrics()
        self.run_log = RunLogger(self.params.results_dir, self.params.run_id, "mission")

        # shared state used by the handlers
        self.state = FlightState.WAITING_FOR_SYSTEM
        self.request_in_progress = False
        self.status: Optional[Status] = None
        self.odometry: Optional[Odometry] = None
        self.scan: Optional[Scan] = None
        self.planner_status: dict = {}
        self.start_z = 0.0
        self.goal_id = 0
        self.pending_path: Optional[List[Point2D]] = None
        self.path_blocked = False
        self.leg_start_position: Optional[Point2D] = None
        self.mission_started_at: Optional[float] = None
        self.last_command = (0.0, 0.0, 0.0)
        self.obstacle_events: List[dict] = []
        self.wait_started_at = self.prearm_started_at = self.next_prearm_at = 0.0
        self.climb_started_at = self.path_wait_started_at = self.hold_started_at = 0.0
        self.hover_started_at: Optional[float] = None
        self.last_missing = None
        self._loop_counter = 0
        self.track = TrackRecorder()

        events_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Status, topics.AP_STATUS, self.on_status, 10)
        self.create_subscription(Odometry, topics.ODOMETRY, self.on_odometry, 10)
        self.create_subscription(LaserScan, topics.SCAN, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, topics.PLANNER_EVENT, self.on_planner_event, events_qos)
        self.create_subscription(String, topics.PLANNER_STATUS, self.on_planner_status, 10)
        self.create_subscription(String, topics.OBSTACLE_EVENT, self.on_obstacle_event, events_qos)
        self.cmd_pub = self.create_publisher(TwistStamped, topics.AP_CMD_VEL, 10)
        self.goal_pub = self.create_publisher(String, topics.GOAL, events_qos)
        self.replan_pub = self.create_publisher(String, topics.REPLAN_REQUEST, events_qos)
        self.status_pub = self.create_publisher(String, topics.MISSION_STATUS, 10)
        visual_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.executed_path_pub = self.create_publisher(Path, topics.EXECUTED_PATH, visual_qos)
        self.pose_pub = self.create_publisher(PoseStamped, topics.DRONE_POSE, visual_qos)
        self.prearm_client = self.create_client(Trigger, topics.AP_PREARM)
        self.mode_client = self.create_client(ModeSwitch, topics.AP_MODE_SWITCH)
        self.arm_client = self.create_client(ArmMotors, topics.AP_ARM)
        self.takeoff_client = self.create_client(Takeoff, topics.AP_TAKEOFF)
        self.create_timer(1.0 / self.params.control_rate, self.control_loop)

        self.get_logger().info(
            f"Mission node started: route {self.params.route}, scenario {self.params.scenario}, "
            f"run {self.params.run_id}"
        )
        self.log("config", str(self.params))

    def _load_params(self) -> MissionParams:
        defaults = MissionParams()
        values = {}
        for item in fields(MissionParams):
            value = self.declare_parameter(item.name, getattr(defaults, item.name)).value
            values[item.name] = float(value) if isinstance(getattr(defaults, item.name), float) else value
        return MissionParams(**values)

    # ------------------------------------------------------------------ #
    # Basic helpers
    # ------------------------------------------------------------------ #
    def now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def log(self, kind: str, message: str) -> None:
        self.run_log.event(self.now(), kind, message)
        if kind in ("state", "waypoint", "emergency", "error", "path_blocked", "obstacle"):
            self.get_logger().info(f"[{kind}] {message}")

    def position(self) -> Point2D:
        return position_from_odometry(self.odometry)

    def yaw(self) -> float:
        return yaw_from_odometry(self.odometry)

    def altitude_above_start(self) -> float:
        if self.odometry is None:
            return 0.0
        return self.odometry.pose.pose.position.z - self.start_z

    @property
    def leg_number(self) -> int:
        return self.mission.index + 1

    # ------------------------------------------------------------------ #
    # Callbacks
    # ------------------------------------------------------------------ #
    def on_status(self, message: Status) -> None:
        self.status = message

    def on_odometry(self, message: Odometry) -> None:
        self.odometry = message
        self.safety.mark("odometry", self.now())
        if self.state in AIRBORNE_STATES:
            self.metrics.add_position(self.position())

    def on_scan(self, message: LaserScan) -> None:
        self.scan = scan_from_msg(message)
        self.safety.mark("scan", self.now())
        if self.state in AIRBORNE_STATES:
            self.metrics.add_lidar(min_valid_range(self.scan))

    def on_planner_status(self, message: String) -> None:
        self.planner_status = parse_json_msg(message) or {}

    def on_planner_event(self, message: String) -> None:
        event = parse_json_msg(message)
        if event is None or event.get("goal_id") != self.goal_id:
            return
        kind = event.get("type")
        leg = int(event.get("leg", self.mission.index))
        if kind == "plan":
            summary = event["summary"]
            self.metrics.add_plan(summary, leg, bool(event.get("replan")), event.get("trigger", ""))
            self.pending_path = points_from_lists(summary["points"])
            self.log("plan", f"plan {event['plan_id']} for waypoint {leg + 1}: "
                             f"{summary['length_m']} m, trigger {event.get('trigger')}")
        elif kind == "blocked":
            self.path_blocked = True
            self.log("path_blocked", f"planner reports blocked path at {event.get('position')}")
        elif kind == "plan_failed":
            summary = event.get("summary") or {}
            self.metrics.add_plan(
                {"success": False, "expanded_cells": summary.get("expanded_cells", 0)},
                leg, bool(event.get("replan")), event.get("trigger", ""),
            )
            self.log("plan_failed", f"waypoint {leg + 1}: {event.get('reason')}")

    def on_obstacle_event(self, message: String) -> None:
        event = parse_json_msg(message)
        if event is None:
            return
        event["mission_state"] = self.state.name
        event["leg"] = self.leg_number
        if self.odometry is not None:
            position = self.position()
            event["drone_position"] = [round(position.x, 3), round(position.y, 3)]
        self.obstacle_events.append(event)
        self.log("obstacle", f"{event.get('name')} spawned at ({event.get('x')}, {event.get('y')})")

    # ------------------------------------------------------------------ #
    # Readiness and mission set-up
    # ------------------------------------------------------------------ #
    def missing_inputs(self) -> List[str]:
        missing = []
        if self.status is None:
            missing.append("ardupilot_status")
        for name, client in (
            ("prearm_service", self.prearm_client),
            ("mode_service", self.mode_client),
            ("arm_service", self.arm_client),
            ("takeoff_service", self.takeoff_client),
        ):
            if not client.service_is_ready():
                missing.append(name)
        missing.extend(self.safety.flight_data_stale(self.now()))
        for key in ("map", "tf"):
            if not self.planner_status.get(key):
                missing.append(f"planner_{key}")
        return missing

    def initialize_mission(self) -> None:
        start = self.position()
        self.start_z = self.odometry.pose.pose.position.z
        targets = self.mission.initialize(start, self.now())
        self.leg_start_position = start
        self.log("mission", f"start ({start.x:.3f}, {start.y:.3f}), targets: " + ", ".join(
            f"P{i + 1}({p.x:.2f}, {p.y:.2f})" for i, p in enumerate(targets)))
        self.run_log.write_json("route.json", {
            "route": self.params.route,
            "start": [start.x, start.y],
            "offsets": [[p.x, p.y] for p in self.mission.offsets],
            "targets": [[p.x, p.y] for p in targets],
        })

    # ------------------------------------------------------------------ #
    # Commands
    # ------------------------------------------------------------------ #
    def publish_velocity(self, vx: float, vy: float, hold_altitude: bool = True) -> None:
        vz = 0.0
        if hold_altitude and self.odometry is not None:
            error = self.params.takeoff_altitude - self.altitude_above_start()
            vz = max(-self.params.max_vertical_speed,
                     min(self.params.max_vertical_speed, self.params.altitude_gain * error))
        speed = math.hypot(vx, vy)
        if speed > self.params.max_speed:  # hard limit of the variant
            vx, vy = vx / speed * self.params.max_speed, vy / speed * self.params.max_speed
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.twist.linear.x = float(vx)
        message.twist.linear.y = float(vy)
        message.twist.linear.z = float(vz)
        self.cmd_pub.publish(message)
        self.last_command = (vx, vy, vz)

    def call_mode_switch(self, mode: int, callback) -> None:
        self.request_in_progress = True
        request = ModeSwitch.Request()
        request.mode = mode
        future = self.mode_client.call_async(request)
        future.add_done_callback(callback)
        self.log("command", f"mode switch to {mode}")

    def send_goal(self) -> None:
        target = self.mission.current_target
        self.goal_id += 1
        self.pending_path = None
        self.path_blocked = False
        self.follower.clear()
        self.leg_start_position = self.position()
        self.goal_pub.publish(json_msg({
            "goal_id": self.goal_id, "leg": self.mission.index, "x": target.x, "y": target.y,
        }))
        self.log("goal", f"waypoint {self.leg_number}: ({target.x:.2f}, {target.y:.2f})")

    def request_replan(self, reason: str) -> None:
        self.replan_pub.publish(json_msg({"goal_id": self.goal_id, "reason": reason}))
        self.log("replan_request", reason)

    def take_pending_path(self) -> bool:
        """Replace the active path by the newest one; the outdated path is
        dropped at once (mechanism of stopping on an outdated route)."""
        if self.pending_path is None:
            return False
        self.follower.set_path(self.pending_path)
        self.pending_path = None
        self.path_blocked = False
        return True

    def stop_and_wait(self, reason: str) -> None:
        self.publish_velocity(0.0, 0.0)
        self.follower.clear()
        self.transition(FlightState.WAITING_FOR_PATH, reason)

    def complete_waypoint(self) -> None:
        position = self.position()
        record = self.mission.record_and_advance(position, self.now())
        self.metrics.waypoints.append(record)
        self.log("waypoint", f"P{record.index + 1} target ({record.target.x:.2f}, "
                             f"{record.target.y:.2f}) actual ({position.x:.3f}, {position.y:.3f}) "
                             f"error {record.error:.3f} m")

    # ------------------------------------------------------------------ #
    # State machine
    # ------------------------------------------------------------------ #
    def transition(self, state: FlightState, reason: str) -> None:
        self.log("state", f"{self.state.name} -> {state.name}: {reason}")
        self.state = state
        handler = HANDLERS.get(state)
        if handler is not None:
            handler.on_enter(self)

    def emergency(self, reason: str) -> None:
        """Safe mission end: stop horizontal motion and land in place."""
        if self.state in (FlightState.EMERGENCY_LANDING, FlightState.WAITING_FOR_LANDING):
            return
        self.metrics.result = reason
        self.log("emergency", reason)
        self.publish_velocity(0.0, 0.0)
        self.request_in_progress = False
        self.transition(FlightState.EMERGENCY_LANDING, reason)

    def fail(self, message: str) -> None:
        self.log("error", message)
        self.get_logger().error(message)
        if self.state in AIRBORNE_STATES:
            self.emergency(message)
            return
        self.metrics.result = message
        self.state = FlightState.ERROR
        self.write_summary()

    def finish(self) -> None:
        if self.metrics.result == "not_started":
            self.metrics.result = "completed"
        self.metrics.success = (
            self.metrics.result == "completed" and self.mission.is_complete
        )
        self.log("state", f"{self.state.name} -> FINISHED: landed, result {self.metrics.result}")
        self.state = FlightState.FINISHED
        self.write_summary()

    def safety_checks(self) -> None:
        """Checks common to every airborne state (section 8.5)."""
        if self.state not in AIRBORNE_STATES:
            return
        if self.status is not None and not self.status.armed:
            self.metrics.result = "unexpected_disarm"
            self.log("error", "drone disarmed unexpectedly")
            self.state = FlightState.ERROR
            self.write_summary()
            return
        stale = self.safety.flight_data_stale(self.now())
        if stale:
            self.emergency("lost_data:" + ",".join(stale))
            return
        if self.safety.timed_out(self.mission_started_at, self.now(), self.params.mission_timeout):
            self.emergency("mission_timeout")
            return
        if self.scan is not None and self.safety.obstacle_level(
            self.scan, None, self.yaw()
        ) == ObstacleLevel.CRITICAL:
            self.emergency("obstacle_closer_than_critical_distance")

    def control_loop(self) -> None:
        if self.state in TERMINAL_STATES:
            return
        self.safety_checks()
        handler = HANDLERS.get(self.state)
        if handler is not None and self.state not in TERMINAL_STATES:
            handler.handle(self)
        self._loop_counter += 1
        if self._loop_counter % 2 == 0:
            self.record_telemetry()
        if self._loop_counter % 5 == 0:
            self.publish_status()
            self.publish_visualisation()

    # ------------------------------------------------------------------ #
    # Logging
    # ------------------------------------------------------------------ #
    def record_telemetry(self) -> None:
        if self.odometry is None:
            return
        position = self.odometry.pose.pose.position
        ahead = None
        if self.scan is not None and (self.last_command[0] or self.last_command[1]):
            direction = math.atan2(self.last_command[1], self.last_command[0]) - self.yaw()
            ahead = sector_clearance(self.scan, direction, math.radians(30.0))
        self.run_log.telemetry({
            "t": self.now(), "state": self.state.name, "leg": self.leg_number,
            "x": position.x, "y": position.y, "z": position.z, "yaw": self.yaw(),
            "vx_cmd": self.last_command[0], "vy_cmd": self.last_command[1],
            "vz_cmd": self.last_command[2],
            "min_lidar": min_valid_range(self.scan) if self.scan is not None else None,
            "ahead_lidar": ahead if ahead is None or math.isfinite(ahead) else None,
        })

    def publish_visualisation(self) -> None:
        """Pose and flown track for RViz2 (frame of /odometry, ENU)."""
        if self.odometry is None:
            return
        self.pose_pub.publish(pose_from_odometry(self.odometry))
        position = self.odometry.pose.pose.position
        if self.state in AIRBORNE_STATES or self.state in LANDING_STATES:
            self.track.add(position.x, position.y, position.z)
        self.executed_path_pub.publish(path_msg_3d(
            self.track.points, self.odometry.header.frame_id or "odom", self.odometry.header.stamp
        ))

    def publish_status(self) -> None:
        status = {"state": self.state.name, "leg": self.mission.index, "t": round(self.now(), 2)}
        if self.odometry is not None:
            position = self.position()
            status["x"], status["y"] = round(position.x, 3), round(position.y, 3)
            if self.leg_start_position is not None:
                status["leg_travel"] = round(distance(position, self.leg_start_position), 3)
        self.status_pub.publish(json_msg(status))

    def write_summary(self) -> None:
        summary = self.metrics.summary()
        summary.update({
            "run_id": self.params.run_id,
            "scenario": self.params.scenario,
            "route": self.params.route,
            "safety_margin": self.params.safety_margin,
            "max_speed": self.params.max_speed,
            "waypoint_tolerance": self.params.waypoint_tolerance,
            "final_state": self.state.name,
            "obstacles": self.obstacle_events,
            "plans": self.metrics.plans,
        })
        self.run_log.write_json("summary.json", summary)
        append_experiment(os.path.join(os.path.dirname(os.path.normpath(self.params.results_dir)),
                                       "experiments.csv"), summary)
        self.get_logger().info(
            f"Mission finished: result={summary['result']}, success={summary['success']}, "
            f"time={summary['mission_time_s']} s, replans={summary['replans']}"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionNode()
    try:
        while rclpy.ok() and node.state not in TERMINAL_STATES:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        node.log("error", "interrupted")
    finally:
        if node.state not in TERMINAL_STATES:
            node.metrics.result = node.metrics.result if node.metrics.result != "not_started" else "interrupted"
            node.write_summary()
        node.run_log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
