"""Tests of the ROS 2 layer that do not need a running simulator: message
conversions, obstacle SDF and the mission state handlers with a fake node.
They need ROS 2 Python packages and are skipped on a machine without them
(run them in the container: scripts/run_tests.ps1)."""
import math
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("ardupilot_msgs")

from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from fpv_coursework.core.config_loader import ObstacleSpec, Trigger  # noqa: E402
from fpv_coursework.core.geometry import Point2D  # noqa: E402
from fpv_coursework.core.lidar import Scan  # noqa: E402
from fpv_coursework.core.mission_manager import MissionManager  # noqa: E402
from fpv_coursework.core.path_follower import FollowerConfig, PathFollower  # noqa: E402
from fpv_coursework.core.safety_monitor import SafetyConfig, SafetyMonitor  # noqa: E402
from fpv_coursework.ros import conversions  # noqa: E402
from fpv_coursework.ros.mission.flight_state import FlightState  # noqa: E402
from fpv_coursework.ros.mission.handlers import HANDLERS  # noqa: E402
from fpv_coursework.core.grid_map import CostGrid, GridMap  # noqa: E402
from fpv_coursework.ros.obstacle_spawner_node import (  # noqa: E402
    manual_obstacles,
    obstacle_sdf,
    remove_command,
    spawn_command,
)


# --------------------------------------------------------------------------- #
# Conversions
# --------------------------------------------------------------------------- #
def test_grid_from_msg_keeps_row_major_layout():
    message = OccupancyGrid()
    message.info.resolution = 0.5
    message.info.width = 3
    message.info.height = 2
    message.info.origin.position.x = -1.0
    message.info.origin.position.y = 2.0
    message.data = [0, 0, 100, -1, 0, 0]
    grid = conversions.grid_from_msg(message, occupied_threshold=50)
    assert grid.values.shape == (2, 3)
    assert grid.is_occupied((0, 2))
    assert grid.unknown_mask()[1, 0]
    assert grid.world_to_cell(Point2D(0.2, 2.6)) == (1, 2)


def test_scan_and_odometry_conversions():
    scan = LaserScan()
    scan.angle_min, scan.angle_increment = -math.pi, 0.5
    scan.range_min, scan.range_max = 0.08, 10.0
    scan.ranges = [1.0, float("inf"), 2.0]
    converted = conversions.scan_from_msg(scan)
    assert list(converted.ranges) == [1.0, float("inf"), 2.0]
    assert converted.angle_min == pytest.approx(-math.pi)

    odometry = Odometry()
    odometry.pose.pose.position.x = 1.5
    odometry.pose.pose.position.y = -2.0
    odometry.pose.pose.orientation.z = math.sin(math.pi / 4)
    odometry.pose.pose.orientation.w = math.cos(math.pi / 4)
    assert conversions.position_from_odometry(odometry) == Point2D(1.5, -2.0)
    assert conversions.yaw_from_odometry(odometry) == pytest.approx(math.pi / 2)


def test_transform_path_and_json_conversions():
    transform = TransformStamped()
    transform.transform.translation.x = 0.3
    transform.transform.translation.y = -0.1
    transform.transform.rotation.z = math.sin(0.05)
    transform.transform.rotation.w = math.cos(0.05)
    result = conversions.transform2d_from_msg(transform)
    assert (result.x, result.y) == pytest.approx((0.3, -0.1))
    assert result.yaw == pytest.approx(0.1)

    path = conversions.path_msg([Point2D(0, 0), Point2D(1, 2)], "odom", Time(), z=2.0)
    assert path.header.frame_id == "odom"
    assert [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in path.poses] == [
        (0.0, 0.0, 2.0), (1.0, 2.0, 2.0)]

    assert conversions.parse_json_msg(conversions.json_msg({"a": 1})) == {"a": 1}
    assert conversions.parse_json_msg(String(data="not json")) is None
    assert conversions.points_from_lists([[1, 2]]) == [Point2D(1, 2)]


def test_obstacle_sdf_and_spawn_command():
    spec = ObstacleSpec("dynamic_box", -2.6, 0.23, 0.4, 0.4, 3.0, Trigger("progress", 1, 1.0))
    sdf = obstacle_sdf(spec)
    assert "<model name='dynamic_box'>" in sdf
    assert "<pose>-2.6 0.23 1.5 0 0 0</pose>" in sdf
    assert sdf.count("<size>0.4 0.4 3.0</size>") == 2
    assert '"' not in sdf  # embedded in a protobuf string
    command = spawn_command("maze", spec)
    assert command[:4] == ["gz", "service", "-s", "/world/maze/create"]
    assert command[-1].startswith('sdf: "') and command[-1].endswith('"')


def test_remove_command_and_manual_obstacle_names():
    command = remove_command("maze", "dynamic_box")
    assert command[:4] == ["gz", "service", "-s", "/world/maze/remove"]
    assert command[-1] == 'name: "dynamic_box" type: MODEL'
    listing = "Available models:\n    - maze\n    - iris\n    - demo_box_17\n    - demo_box_9\n"
    assert manual_obstacles(listing) == ["demo_box_17", "demo_box_9"]
    assert manual_obstacles("Available models:\n    - iris\n") == []


def test_costmap_msg_marks_inflated_zone_and_unknown():
    grid = GridMap(4, 3, 0.5, -1.0, 2.0, [0, 0, 0, -1,
                                          0, 100, 0, -1,
                                          0, 0, 0, -1])
    costs = CostGrid.from_map(grid, 0.3)
    message = conversions.costmap_msg(costs, "map", Time())
    assert (message.info.width, message.info.height) == (4, 3)
    assert message.info.origin.position.x == -1.0 and message.info.origin.position.y == 2.0
    data = list(message.data)
    assert data[5] == 100                    # the occupied cell itself
    assert data[4] == 100 and data[1] == 100  # its 4-neighbours lie inside the margin
    assert data[3] == -1 and data[11] == -1   # unknown column stays unknown


def test_visualisation_messages_keep_odometry_frame():
    odometry = Odometry()
    odometry.header.frame_id = "odom"
    odometry.pose.pose.position.x, odometry.pose.pose.position.z = 1.5, 2.0
    pose = conversions.pose_from_odometry(odometry)
    assert pose.header.frame_id == "odom" and pose.pose.position.x == 1.5
    path = conversions.path_msg_3d([(0.0, 0.0, 0.2), (1.0, 0.5, 2.0)], "odom", Time())
    assert [p.pose.position.z for p in path.poses] == [0.2, 2.0]


# --------------------------------------------------------------------------- #
# State handlers with a fake mission node
# --------------------------------------------------------------------------- #
class FakeNode:
    """Minimal stand-in for MissionNode: real core objects, recorded commands."""

    def __init__(self, position=Point2D(0, 0)):
        self.params = SimpleNamespace(
            replan_timeout=20.0, leg_timeout=150.0, waypoint_hold=1.0,
            takeoff_altitude=2.0, hover_before_mission=3.0, takeoff_timeout=60.0,
        )
        self.mission = MissionManager(
            [Point2D(-1.0, 0.0), Point2D(-1.0, -1.0), Point2D(0.0, -1.0), Point2D(0.0, -2.0)], 0.2)
        self.follower = PathFollower(FollowerConfig(max_speed=0.6, tolerance=0.2))
        self.safety = SafetyMonitor(SafetyConfig())
        self.scan = Scan([5.0] * 360, -math.pi, 2 * math.pi / 360, 0.08, 10.0)
        self.state = FlightState.FOLLOWING_PATH
        self.time = 100.0
        self._position = position
        self.pending_path = None
        self.path_blocked = False
        self.commands, self.events, self.replans = [], [], []
        self.goals = 0
        self.mission.initialize(position, self.time)

    # API used by the handlers
    def now(self):
        return self.time

    def position(self):
        return self._position

    def yaw(self):
        return 0.0

    def altitude_above_start(self):
        return 2.0

    @property
    def leg_number(self):
        return self.mission.index + 1

    def publish_velocity(self, vx, vy, hold_altitude=True):
        self.commands.append((vx, vy))

    def transition(self, state, reason):
        self.state = state
        HANDLERS[state].on_enter(self) if state in HANDLERS else None

    def emergency(self, reason):
        self.events.append(("emergency", reason))
        self.state = FlightState.EMERGENCY_LANDING

    def log(self, kind, message):
        self.events.append((kind, message))

    def send_goal(self):
        self.goals += 1

    def request_replan(self, reason):
        self.replans.append(reason)

    def take_pending_path(self):
        if self.pending_path is None:
            return False
        self.follower.set_path(self.pending_path)
        self.pending_path = None
        return True

    def stop_and_wait(self, reason):
        self.publish_velocity(0.0, 0.0)
        self.follower.clear()
        self.transition(FlightState.WAITING_FOR_PATH, reason)

    def complete_waypoint(self):
        self.mission.record_and_advance(self._position, self.time)


def step(node):
    HANDLERS[node.state].handle(node)


def test_requesting_path_waits_then_follows():
    node = FakeNode()
    node.transition(FlightState.REQUESTING_PATH, "test")
    assert node.goals == 1
    step(node)
    assert node.state == FlightState.REQUESTING_PATH and node.commands[-1] == (0.0, 0.0)
    node.pending_path = [Point2D(0, 0), Point2D(4.0, 0.0)]
    step(node)
    assert node.state == FlightState.FOLLOWING_PATH


def test_requesting_path_times_out_to_emergency():
    node = FakeNode()
    node.transition(FlightState.REQUESTING_PATH, "test")
    node.time += 21.0
    step(node)
    assert node.state == FlightState.EMERGENCY_LANDING
    assert ("emergency", "no_path_to_waypoint") in node.events


def test_following_path_moves_towards_target_with_speed_limit():
    node = FakeNode()
    node.follower.set_path([Point2D(0, 0), Point2D(1.0, 0.0)])
    step(node)
    vx, vy = node.commands[-1]
    assert vx > 0 and abs(vy) < 1e-9
    assert math.hypot(vx, vy) <= 0.6 + 1e-9


def test_blocked_path_stops_and_waits_for_new_path():
    node = FakeNode()
    node.follower.set_path([Point2D(0, 0), Point2D(1.0, 0.0)])
    node.path_blocked = True
    step(node)
    assert node.state == FlightState.WAITING_FOR_PATH
    assert node.commands[-1] == (0.0, 0.0) and not node.follower.has_path
    step(node)
    assert node.state == FlightState.WAITING_FOR_PATH
    node.pending_path = [Point2D(0, 0), Point2D(0.0, 1.0), Point2D(1.0, 0.0)]
    step(node)
    assert node.state == FlightState.FOLLOWING_PATH


def test_waiting_for_path_times_out_to_emergency():
    node = FakeNode()
    node.transition(FlightState.WAITING_FOR_PATH, "test")
    node.time += 20.5
    step(node)
    assert node.state == FlightState.EMERGENCY_LANDING


def test_lidar_stop_requests_replan():
    node = FakeNode()
    node.follower.set_path([Point2D(0, 0), Point2D(3.0, 0.0)])
    ranges = [5.0] * 360
    ranges[180] = 0.4  # straight ahead (angle 0) closer than the stop distance
    node.scan = Scan(ranges, -math.pi, 2 * math.pi / 360, 0.08, 10.0)
    step(node)
    assert node.replans == ["lidar_stop"]
    assert node.state == FlightState.WAITING_FOR_PATH


def test_reaching_waypoint_holds_then_selects_next_or_lands():
    node = FakeNode(position=Point2D(1.0, 0.0))  # P1 = (0-(-1), 0) = (1, 0) for start (0,0)
    node.mission = MissionManager([Point2D(0.0, 0.0)] * 4, 0.2)
    node.mission.initialize(Point2D(1.0, 0.0), node.time)
    node.follower.set_path([Point2D(0.9, 0.0), Point2D(1.0, 0.0)])
    step(node)
    assert node.state == FlightState.WAYPOINT_HOLD
    step(node)  # hold time not elapsed yet
    assert node.state == FlightState.WAYPOINT_HOLD and node.mission.index == 0
    node.time += 1.0
    step(node)
    assert node.state == FlightState.REQUESTING_PATH and node.mission.index == 1
    for _ in range(3):
        node.transition(FlightState.WAYPOINT_HOLD, "test")
        node.time += 1.0
        step(node)
    assert node.mission.is_complete
    assert node.state == FlightState.LANDING


def test_leg_timeout_triggers_emergency():
    node = FakeNode()
    node.follower.set_path([Point2D(0, 0), Point2D(3.0, 0.0)])
    node.time += 151.0
    step(node)
    assert node.state == FlightState.EMERGENCY_LANDING


def test_climbing_hovers_before_mission():
    node = FakeNode()
    node.transition(FlightState.CLIMBING, "test")
    node.mission_started_at = None
    step(node)  # altitude 2.0 reached -> hover starts
    assert node.state == FlightState.CLIMBING
    node.time += 3.0
    step(node)
    assert node.state == FlightState.REQUESTING_PATH
    assert node.mission_started_at == node.time
