"""Readiness check, pre-arm check, GUIDED mode and arming (FR-1, FR-2)."""
from __future__ import annotations

from functools import partial
from typing import TYPE_CHECKING

from ardupilot_msgs.srv import ArmMotors
from std_srvs.srv import Trigger

from ..flight_state import FlightState
from .base import StateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class WaitingForSystemHandler(StateHandler):
    """Waits until ArduPilot, services, odometry, LiDAR, SLAM map and TF are
    available; fixes the actual start position (x0, y0)."""

    def on_enter(self, node: "MissionNode") -> None:
        node.wait_started_at = node.now()
        node.last_missing = None

    def handle(self, node: "MissionNode") -> None:
        missing = node.missing_inputs()
        if missing:
            if missing != node.last_missing:
                node.log("waiting", "missing: " + ", ".join(missing))
                node.last_missing = missing
            if node.now() - node.wait_started_at > node.params.map_timeout:
                node.fail("System not ready: " + ", ".join(missing))
            return
        node.initialize_mission()
        node.transition(FlightState.PREARM_CHECK, "all inputs available")


class PrearmCheckHandler(StateHandler):
    """Retries the pre-arm check while the EKF converges after start."""

    def on_enter(self, node: "MissionNode") -> None:
        node.prearm_started_at = node.now()
        node.next_prearm_at = 0.0

    def handle(self, node: "MissionNode") -> None:
        if node.request_in_progress or node.now() < node.next_prearm_at:
            return
        if node.now() - node.prearm_started_at > node.params.prearm_timeout:
            node.fail("Pre-arm check did not pass in time")
            return
        node.request_in_progress = True
        future = node.prearm_client.call_async(Trigger.Request())
        future.add_done_callback(partial(self.done, node))

    def done(self, node: "MissionNode", future) -> None:
        node.request_in_progress = False
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001 - service failure is reported
            node.fail(f"Pre-arm service failed: {error}")
            return
        if not response.success:
            node.log("prearm", f"not armable yet: {response.message}")
            node.next_prearm_at = node.now() + 3.0
            return
        node.transition(FlightState.SETTING_GUIDED, "pre-arm check passed")


class SettingGuidedHandler(StateHandler):
    def handle(self, node: "MissionNode") -> None:
        if not node.request_in_progress:
            node.call_mode_switch(node.GUIDED_MODE, partial(self.done, node))

    def done(self, node: "MissionNode", future) -> None:
        node.request_in_progress = False
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001
            node.fail(f"GUIDED mode request failed: {error}")
            return
        if not response.status or response.curr_mode != node.GUIDED_MODE:
            node.fail(f"Could not enable GUIDED mode, current mode: {response.curr_mode}")
            return
        node.transition(FlightState.ARMING, "GUIDED mode enabled")


class ArmingHandler(StateHandler):
    def handle(self, node: "MissionNode") -> None:
        if node.request_in_progress:
            return
        node.request_in_progress = True
        request = ArmMotors.Request()
        request.arm = True
        future = node.arm_client.call_async(request)
        future.add_done_callback(partial(self.done, node))

    def done(self, node: "MissionNode", future) -> None:
        node.request_in_progress = False
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001
            node.fail(f"Arming service failed: {error}")
            return
        if not response.result:
            node.fail("ArduPilot rejected the arming request")
            return
        node.transition(FlightState.TAKING_OFF, "motors armed")
