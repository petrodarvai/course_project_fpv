"""Normal and emergency landing (FR-11, FR-12)."""
from __future__ import annotations

from functools import partial
from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class LandingHandler(StateHandler):
    """Switches ArduPilot to LAND. Shared by normal and emergency landing."""

    def handle(self, node: "MissionNode") -> None:
        node.publish_velocity(0.0, 0.0, hold_altitude=False)
        if not node.request_in_progress:
            node.call_mode_switch(node.LAND_MODE, partial(self.done, node))

    def done(self, node: "MissionNode", future) -> None:
        node.request_in_progress = False
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001
            node.fail(f"LAND mode request failed: {error}")
            return
        if not response.status or response.curr_mode != node.LAND_MODE:
            node.fail(f"Could not enable LAND mode, current mode: {response.curr_mode}")
            return
        node.transition(FlightState.WAITING_FOR_LANDING, "LAND mode enabled")


class WaitingForLandingHandler(StateHandler):
    def handle(self, node: "MissionNode") -> None:
        if node.status is None:
            return
        if not node.status.flying or not node.status.armed:
            node.metrics.landed_at = node.now()
            node.finish()
