"""Names of the topics and services shared by the coursework nodes."""

# ArduPilot DDS interface
AP_STATUS = "/ap/v1/status"
AP_CMD_VEL = "/ap/v1/cmd_vel"
AP_PREARM = "/ap/v1/prearm_check"
AP_MODE_SWITCH = "/ap/v1/mode_switch"
AP_ARM = "/ap/v1/arm_motors"
AP_TAKEOFF = "/ap/v1/experimental/takeoff"

# Gazebo bridge and SLAM
ODOMETRY = "/odometry"
SCAN = "/scan"
MAP = "/map"

# Coursework interfaces (JSON in std_msgs/String for easy logging)
GOAL = "/coursework/goal"                    # mission -> planner
REPLAN_REQUEST = "/coursework/replan_request"  # mission -> planner
PLANNED_PATH = "/planned_path"               # planner -> RViz (nav_msgs/Path, transient local)
PLANNER_EVENT = "/coursework/planner_event"  # planner -> mission
PLANNER_STATUS = "/coursework/planner_status"
MISSION_STATUS = "/coursework/mission_status"  # mission -> spawner, logger
OBSTACLE_EVENT = "/coursework/obstacle_event"  # spawner -> mission
INFLATED_MAP = "/coursework/inflated_map"    # planner -> RViz: C-space (inflated obstacles)
EXECUTED_PATH = "/executed_path"             # mission -> RViz: flown track
DRONE_POSE = "/drone_pose_rviz"              # mission -> RViz: current pose
