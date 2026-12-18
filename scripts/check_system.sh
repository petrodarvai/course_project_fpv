#!/usr/bin/env bash
# T1: checks that the simulator, ArduPilot, ROS 2 bridge and sensors are ready.
# Run inside the container:  bash scripts/check_system.sh [report_file]
source /opt/ros/humble/setup.bash
source /opt/ardu_ws/install/setup.bash
REPORT="${1:-/dev/stdout}"
FAIL=0
check() {  # name, command
  # a check passes when the command succeeds and prints something
  if out="$(eval "$2" 2>&1)" && [ -n "$out" ]; then echo "PASS  $1  ${out}"; else echo "FAIL  $1  ${out}"; FAIL=1; fi
}
{
  echo "T1 system check $(date -Iseconds)"
  check "gazebo_world_maze"   "gz service -l | grep -q '/world/maze/create' && echo 'world maze is running'"
  check "real_time_factor"     "timeout 10 gz topic -e -n 1 -t /stats | awk '/real_time_factor/ {print \$2}'"
  check "topic /ap/v1/status" "timeout 10 ros2 topic echo --once /ap/v1/status ardupilot_msgs/msg/Status --field mode | awk 'NR==1 {print \"mode=\"\$1}'"
  for t in /odometry /scan /tf; do
    check "topic $t" "timeout 10 ros2 topic echo --once $t >/dev/null && echo 'messages received'"
  done
  check "scan_rate (wall clock)" "timeout 12 ros2 topic hz /scan --window 20 2>/dev/null | awk '/average rate/ {print \$3\" Hz\"; exit}' | grep Hz"
  check "scan_parameters" "timeout 10 ros2 topic echo --once /scan --field range_max | awk 'NR==1 {print \"range_max=\"\$1}'"
  ros2 service list > /tmp/services.txt 2>/dev/null
  for s in /ap/v1/prearm_check /ap/v1/mode_switch /ap/v1/arm_motors /ap/v1/experimental/takeoff; do
    check "service $s" "grep -qx $s /tmp/services.txt && echo available"
  done
  check "tf odom->base_link" "timeout 8 ros2 run tf2_ros tf2_echo odom base_link 2>/dev/null | grep -m1 Translation"
  check "start_position" "timeout 10 ros2 topic echo --once /odometry --field pose.pose.position | tr '\n' ' '"
  check "prearm_check" "timeout 15 ros2 service call /ap/v1/prearm_check std_srvs/srv/Trigger | grep -o 'success=[A-Za-z]*'"
  [ "$FAIL" = 0 ] && echo "RESULT: PASS" || echo "RESULT: FAIL"
} | tee "$REPORT"
