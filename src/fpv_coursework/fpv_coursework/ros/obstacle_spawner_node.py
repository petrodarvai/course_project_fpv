"""Creates the additional obstacles of a test scenario in Gazebo.

Obstacles and the moments they appear are described in
``config/scenarios/*.yaml`` (NFR-9). ``before_takeoff`` obstacles are created
at start-up; ``progress`` obstacles are created in flight, when the mission
flies to the given waypoint and has moved ``min_travel`` metres on that leg.
Gazebo is called through ``gz service .../create``. When the node stops
(mission finished, emergency landing or Ctrl+C) every scenario obstacle and
every manual ``demo_box_*`` is removed in ``finally``.
"""
from __future__ import annotations

import os
import re
import subprocess
from typing import Dict, List

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from ..core.config_loader import ObstacleSpec, load_scenario
from . import topics
from .conversions import json_msg, parse_json_msg

FLIGHT_STATES = {"FOLLOWING_PATH", "WAITING_FOR_PATH", "REQUESTING_PATH"}
MANUAL_PREFIX = "demo_box_"


def obstacle_sdf(spec: ObstacleSpec) -> str:
    """SDF of a static box; single quotes keep the protobuf string simple."""
    size = f"{spec.size_x} {spec.size_y} {spec.height}"
    return (
        f"<sdf version='1.9'><model name='{spec.name}'><static>true</static>"
        f"<pose>{spec.x} {spec.y} {spec.height / 2.0} 0 0 0</pose>"
        f"<link name='link'>"
        f"<collision name='collision'><geometry><box><size>{size}</size></box></geometry></collision>"
        f"<visual name='visual'><geometry><box><size>{size}</size></box></geometry>"
        f"<material><ambient>0.9 0.2 0.1 1</ambient><diffuse>0.9 0.2 0.1 1</diffuse></material>"
        f"</visual></link></model></sdf>"
    )


def spawn_command(world: str, spec: ObstacleSpec) -> List[str]:
    return [
        "gz", "service", "-s", f"/world/{world}/create",
        "--reqtype", "gz.msgs.EntityFactory",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", "5000",
        "--req", f'sdf: "{obstacle_sdf(spec)}"',
    ]


def remove_command(world: str, name: str) -> List[str]:
    return [
        "gz", "service", "-s", f"/world/{world}/remove",
        "--reqtype", "gz.msgs.Entity",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", "3000",
        "--req", f'name: "{name}" type: MODEL',
    ]


def manual_obstacles(model_list: str) -> List[str]:
    """Names of obstacles added by scripts/spawn_obstacle.* in ``gz model --list``."""
    return sorted(set(re.findall(rf"\b{MANUAL_PREFIX}\w+", model_list)))


class ObstacleSpawnerNode(Node):
    def __init__(self) -> None:
        super().__init__("obstacle_spawner_node")
        scenario_name = self.declare_parameter("scenario", "t2_no_obstacle").value
        scenario_file = self.declare_parameter("scenario_file", "").value
        self.world = self.declare_parameter("world_name", "maze").value
        self.remove_on_exit = bool(self.declare_parameter("remove_on_exit", True).value)
        if not scenario_file:
            scenario_file = os.path.join(
                get_package_share_directory("fpv_coursework"),
                "config", "scenarios", f"{scenario_name}.yaml",
            )
        self.scenario = load_scenario(scenario_file)
        self.spawned: Dict[str, bool] = {o.name: False for o in self.scenario.obstacles}
        events_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        self.event_pub = self.create_publisher(String, topics.OBSTACLE_EVENT, events_qos)
        self.create_subscription(String, topics.MISSION_STATUS, self.on_mission_status, 10)
        self.create_timer(2.0, self.spawn_before_takeoff)
        self.get_logger().info(
            f"Scenario '{self.scenario.name}': {len(self.scenario.obstacles)} obstacle(s)"
        )

    def spawn(self, spec: ObstacleSpec, context: str) -> None:
        if self.spawned[spec.name]:
            return
        try:
            result = subprocess.run(
                spawn_command(self.world, spec), capture_output=True, text=True, timeout=10
            )
        except (OSError, subprocess.TimeoutExpired) as error:
            self.get_logger().warning(f"Spawning {spec.name} failed: {error}")
            return
        if result.returncode != 0 or "true" not in result.stdout:
            self.get_logger().warning(
                f"Spawning {spec.name} failed: {result.stdout.strip()} {result.stderr.strip()}"
            )
            return
        self.spawned[spec.name] = True
        stamp = self.get_clock().now().nanoseconds / 1e9
        self.event_pub.publish(json_msg({
            "name": spec.name, "x": spec.x, "y": spec.y,
            "size": [spec.size_x, spec.size_y, spec.height],
            "trigger": spec.trigger.type, "context": context, "t": round(stamp, 3),
        }))
        self.get_logger().info(f"Obstacle {spec.name} created at ({spec.x}, {spec.y}) [{context}]")

    def remove_obstacles(self) -> List[str]:
        """Removes scenario and manual obstacles; returns the removed names."""
        names = [name for name, created in self.spawned.items() if created]
        try:
            listing = subprocess.run(["gz", "model", "--list"], capture_output=True, text=True, timeout=10)
            names += manual_obstacles(listing.stdout)
        except (OSError, subprocess.TimeoutExpired):
            pass
        removed = []
        for name in names:
            try:
                result = subprocess.run(
                    remove_command(self.world, name), capture_output=True, text=True, timeout=5
                )
            except (OSError, subprocess.TimeoutExpired):
                continue
            if result.returncode == 0 and "true" in result.stdout:
                removed.append(name)
                self.spawned[name] = False
        return removed

    def spawn_before_takeoff(self) -> None:
        for spec in self.scenario.obstacles:
            if spec.trigger.type == "before_takeoff":
                self.spawn(spec, "before_takeoff")

    def on_mission_status(self, message: String) -> None:
        status = parse_json_msg(message)
        if status is None or status.get("state") not in FLIGHT_STATES:
            return
        for spec in self.scenario.obstacles:
            trigger = spec.trigger
            if trigger.type != "progress" or self.spawned[spec.name]:
                continue
            if int(status.get("leg", -1)) + 1 != trigger.waypoint:
                continue
            if float(status.get("leg_travel", 0.0)) >= trigger.min_travel:
                self.spawn(spec, f"in flight, leg {trigger.waypoint}, "
                                 f"travel {status.get('leg_travel')} m")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleSpawnerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():  # otherwise a message arrived while rclpy was shutting down
            raise
    finally:
        if node.remove_on_exit:
            removed = node.remove_obstacles()
            print(f"[obstacle_spawner_node] removed obstacles: {removed or 'none'}", flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
