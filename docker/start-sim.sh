#!/usr/bin/env bash
# Container entry point: virtual display + noVNC, build of the ROS 2
# workspace, Gazebo GUI and the simulation (Gazebo server, ArduPilot SITL,
# DDS agent, ROS-Gazebo bridge) with the standard maze.sdf world.
set -eo pipefail

WS=/workspace/coursework
export DISPLAY=:99
export QT_X11_NO_MITSHM=1
export LIBGL_ALWAYS_SOFTWARE=1
export XDG_RUNTIME_DIR=/tmp/runtime-root
mkdir -p "$XDG_RUNTIME_DIR" && chmod 700 "$XDG_RUNTIME_DIR"

# A stale lock left by a container restart prevents Xvfb from starting
rm -f /tmp/.X99-lock /tmp/.X11-unix/X99
Xvfb "$DISPLAY" -screen 0 1280x800x24 -ac +extension GLX +render -noreset &
until xdpyinfo -display "$DISPLAY" >/dev/null 2>&1; do sleep 0.2; done
fluxbox >/tmp/fluxbox.log 2>&1 &
x11vnc -display "$DISPLAY" -forever -shared -nopw -localhost -rfbport 5900 \
  -noxdamage -wait 50 -defer 50 >/tmp/x11vnc.log 2>&1 &
websockify --web=/usr/share/novnc 6080 localhost:5900 >/tmp/novnc.log 2>&1 &

source /opt/ros/humble/setup.bash
source /opt/ardu_ws/install/setup.bash

echo "Building the coursework workspace..."
cd "$WS"
colcon build --symlink-install --packages-select fpv_coursework >/tmp/colcon.log 2>&1 \
  || { cat /tmp/colcon.log; exit 1; }
source "$WS/install/setup.bash"

gz sim -g --gui-config "$WS/docker/gazebo_gui.config" >/tmp/gazebo-gui.log 2>&1 &
(
  until wmctrl -l 2>/dev/null | grep -qi gazebo; do sleep 1; done
  WINDOW_ID="$(wmctrl -l | awk 'tolower($0) ~ /gazebo/ {print $1; exit}')"
  wmctrl -i -r "$WINDOW_ID" -b add,maximized_vert,maximized_horz
) &

# SITL writes eeprom.bin, logs and parameters to the current directory;
# keep them inside the container so every run starts clean.
mkdir -p /tmp/sitl && cd /tmp/sitl
echo "Starting Gazebo server, ArduPilot SITL and ROS 2 bridge..."
exec ros2 launch fpv_coursework sim.launch.py
