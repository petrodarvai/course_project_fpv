#!/usr/bin/env bash
# Runs one mission inside the container and waits until it ends.
# Usage (inside the container):
#   bash scripts/run_mission.sh scenario:=t3_static run_id:=t3 safety_margin:=0.8
set -eo pipefail
cd /workspace/coursework
source /opt/ros/humble/setup.bash
source /opt/ardu_ws/install/setup.bash
source install/setup.bash
exec ros2 launch fpv_coursework mission.launch.py "$@" 2>&1
