"""States of the mission state machine (extends the lab 2 example)."""
from enum import Enum, auto


class FlightState(Enum):
    WAITING_FOR_SYSTEM = auto()   # FR-1: ArduPilot, topics, services, SLAM, TF
    PREARM_CHECK = auto()
    SETTING_GUIDED = auto()       # FR-2
    ARMING = auto()
    TAKING_OFF = auto()
    CLIMBING = auto()             # wait for altitude, then hover
    REQUESTING_PATH = auto()      # goal sent to the planner, waiting for a path
    FOLLOWING_PATH = auto()       # FR-7
    WAITING_FOR_PATH = auto()     # stopped: path blocked or LiDAR stop (FR-9, FR-10)
    WAYPOINT_HOLD = auto()        # FR-8: zero command, fix the result
    LANDING = auto()              # FR-11
    EMERGENCY_LANDING = auto()    # FR-12
    WAITING_FOR_LANDING = auto()
    FINISHED = auto()
    ERROR = auto()


AIRBORNE_STATES = {
    FlightState.CLIMBING,
    FlightState.REQUESTING_PATH,
    FlightState.FOLLOWING_PATH,
    FlightState.WAITING_FOR_PATH,
    FlightState.WAYPOINT_HOLD,
}

TERMINAL_STATES = {FlightState.FINISHED, FlightState.ERROR}
