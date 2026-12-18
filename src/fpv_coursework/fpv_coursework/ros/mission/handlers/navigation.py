"""Route execution: request a path, follow it, stop and wait for a new path,
hold at a waypoint (FR-6 ... FR-10)."""
from __future__ import annotations

import math
from typing import TYPE_CHECKING

from ....core.safety_monitor import ObstacleLevel
from ..flight_state import FlightState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class RequestingPathHandler(StateHandler):
    """Sends the current waypoint to the planner and waits for the path."""

    def on_enter(self, node: "MissionNode") -> None:
        node.send_goal()
        node.path_wait_started_at = node.now()

    def handle(self, node: "MissionNode") -> None:
        node.publish_velocity(0.0, 0.0)
        if node.take_pending_path():
            node.transition(FlightState.FOLLOWING_PATH, f"path for waypoint {node.leg_number}")
            return
        if node.now() - node.path_wait_started_at > node.params.replan_timeout:
            node.emergency("no_path_to_waypoint")


class FollowingPathHandler(StateHandler):
    def handle(self, node: "MissionNode") -> None:
        if node.path_blocked:
            node.path_blocked = False
            node.stop_and_wait("path blocked by a new obstacle")
            return
        if node.take_pending_path():
            node.log("path", "switched to a newer path")
        if node.mission.leg_elapsed(node.now()) > node.params.leg_timeout:
            node.emergency("leg_timeout")
            return

        position = node.position()
        command = node.follower.compute(position)
        if command.reached:
            node.publish_velocity(0.0, 0.0)
            node.transition(FlightState.WAYPOINT_HOLD, f"waypoint {node.leg_number} reached")
            return

        direction = math.atan2(command.vy, command.vx)
        level = node.safety.obstacle_level(node.scan, direction, node.yaw())
        if level == ObstacleLevel.STOP:
            node.request_replan("lidar_stop")
            node.stop_and_wait("obstacle ahead closer than the stop distance")
            return
        node.publish_velocity(command.vx, command.vy)


class WaitingForPathHandler(StateHandler):
    """Horizontal motion stopped; waits for a valid path (section 8.4)."""

    def on_enter(self, node: "MissionNode") -> None:
        node.path_wait_started_at = node.now()

    def handle(self, node: "MissionNode") -> None:
        node.publish_velocity(0.0, 0.0)
        if node.take_pending_path():
            node.transition(FlightState.FOLLOWING_PATH, "new path received, mission continues")
            return
        if node.now() - node.path_wait_started_at > node.params.replan_timeout:
            node.emergency("no_path_after_blocking")


class WaypointHoldHandler(StateHandler):
    """Zero command, fixes the result, then selects the next target."""

    def on_enter(self, node: "MissionNode") -> None:
        node.hold_started_at = node.now()

    def handle(self, node: "MissionNode") -> None:
        node.publish_velocity(0.0, 0.0)
        if node.now() - node.hold_started_at < node.params.waypoint_hold:
            return
        node.complete_waypoint()
        if node.mission.is_complete:
            node.transition(FlightState.LANDING, "last waypoint reached")
        else:
            node.transition(FlightState.REQUESTING_PATH, f"next waypoint {node.leg_number}")
