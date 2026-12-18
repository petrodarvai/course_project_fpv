#!/usr/bin/env bash
# Creates a box obstacle in the running simulation (demonstration, section 13).
# Inside the container:  bash scripts/spawn_obstacle.sh <x> <y> [name] [size]
# Coordinates are in the Gazebo world = odom frame (start of the drone is 8.4, 1.6).
set -e
X="${1:?x}"; Y="${2:?y}"; NAME="${3:-demo_box_$(date +%s)}"; SIZE="${4:-0.4}"
SDF="<sdf version='1.9'><model name='${NAME}'><static>true</static><pose>${X} ${Y} 1.5 0 0 0</pose><link name='link'><collision name='c'><geometry><box><size>${SIZE} ${SIZE} 3</size></box></geometry></collision><visual name='v'><geometry><box><size>${SIZE} ${SIZE} 3</size></box></geometry><material><ambient>0.9 0.2 0.1 1</ambient><diffuse>0.9 0.2 0.1 1</diffuse></material></visual></link></model></sdf>"
gz service -s /world/maze/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
  --timeout 5000 --req "sdf: \"${SDF}\""
echo "obstacle ${NAME} at (${X}, ${Y})"
