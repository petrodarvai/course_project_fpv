"""Take-off and climb to the mission altitude (FR-2)."""
from __future__ import annotations

from functools import partial
from typing import TYPE_CHECKING

from ardupilot_msgs.srv import Takeoff

from ..flight_state import FlightState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class TakingOffHandler(StateHandler):
    def handle(self, node: "MissionNode") -> None:
        if node.request_in_progress:
            return
        node.request_in_progress = True
        request = Takeoff.Request()
        request.alt = float(node.params.takeoff_altitude)
        node.metrics.takeoff_started_at = node.now()
        future = node.takeoff_client.call_async(request)
        future.add_done_callback(partial(self.done, node))
        node.log("command", f"takeoff to {node.params.takeoff_altitude:.1f} m")

    def done(self, node: "MissionNode", future) -> None:
        node.request_in_progress = False
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001
            node.fail(f"Takeoff service failed: {error}")
            return
        if not response.status:
            node.fail("ArduPilot rejected the takeoff request")
            return
        node.transition(FlightState.CLIMBING, "takeoff accepted")


class ClimbingHandler(StateHandler):
    """Waits for 90 % of the altitude, then hovers before the mission."""

    def on_enter(self, node: "MissionNode") -> None:
        node.climb_started_at = node.now()
        node.hover_started_at = None

    def handle(self, node: "MissionNode") -> None:
        altitude = node.altitude_above_start()
        if node.hover_started_at is None:
            if node.now() - node.climb_started_at > node.params.takeoff_timeout:
                node.emergency("takeoff_timeout")
                return
            if altitude < 0.9 * node.params.takeoff_altitude:
                return
            node.hover_started_at = node.now()
            node.log("climb", f"altitude {altitude:.2f} m reached, hovering")
        node.publish_velocity(0.0, 0.0)
        if node.now() - node.hover_started_at >= node.params.hover_before_mission:
            node.mission_started_at = node.now()
            node.transition(FlightState.REQUESTING_PATH, "hover finished, mission starts")
