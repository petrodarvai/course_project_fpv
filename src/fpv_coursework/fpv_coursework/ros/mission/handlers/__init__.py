"""State handler map. A new behaviour is added as a new handler class and
one entry here, without changing the existing handlers (NFR-9)."""
from typing import Dict

from ..flight_state import FlightState
from .base import StateHandler
from .landing import LandingHandler, WaitingForLandingHandler
from .navigation import (
    FollowingPathHandler,
    RequestingPathHandler,
    WaitingForPathHandler,
    WaypointHoldHandler,
)
from .startup import (
    ArmingHandler,
    PrearmCheckHandler,
    SettingGuidedHandler,
    WaitingForSystemHandler,
)
from .takeoff import ClimbingHandler, TakingOffHandler

HANDLERS: Dict[FlightState, StateHandler] = {
    FlightState.WAITING_FOR_SYSTEM: WaitingForSystemHandler(),
    FlightState.PREARM_CHECK: PrearmCheckHandler(),
    FlightState.SETTING_GUIDED: SettingGuidedHandler(),
    FlightState.ARMING: ArmingHandler(),
    FlightState.TAKING_OFF: TakingOffHandler(),
    FlightState.CLIMBING: ClimbingHandler(),
    FlightState.REQUESTING_PATH: RequestingPathHandler(),
    FlightState.FOLLOWING_PATH: FollowingPathHandler(),
    FlightState.WAITING_FOR_PATH: WaitingForPathHandler(),
    FlightState.WAYPOINT_HOLD: WaypointHoldHandler(),
    FlightState.LANDING: LandingHandler(),
    FlightState.EMERGENCY_LANDING: LandingHandler(),
    FlightState.WAITING_FOR_LANDING: WaitingForLandingHandler(),
}
