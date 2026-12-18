#!/usr/bin/env bash
 
set -eo pipefail
 
export DISPLAY=:99
export QT_X11_NO_MITSHM=1
export LIBGL_ALWAYS_SOFTWARE=1
export XDG_RUNTIME_DIR=/tmp/runtime-root
 
mkdir -p "$XDG_RUNTIME_DIR"

chmod 700 "$XDG_RUNTIME_DIR"
 
echo "Starting virtual display..."
 
Xvfb "$DISPLAY" \
  -screen 0 1024x756x24 \
  -ac \
  +extension GLX \
  +render \
  -noreset &
 
until xdpyinfo -display "$DISPLAY" >/dev/null 2>&1; do
  sleep 0.2
done
 
echo "Starting window manager..."
 
fluxbox >/tmp/fluxbox.log 2>&1 &
 
echo "Starting VNC server..."
 
x11vnc \
  -display "$DISPLAY" \
  -forever \
  -shared \
  -nopw \
  -localhost \
  -rfbport 5900 \
  -noxdamage \
  -wait 50 \
  -defer 50 \
  >/tmp/x11vnc.log 2>&1 &
 
echo "Starting noVNC on port 6080..."
 
websockify \
  --web=/usr/share/novnc \
  6080 \
  localhost:5900 \
  >/tmp/novnc.log 2>&1 &
 
source /opt/ros/humble/setup.bash
source /opt/ardu_ws/install/setup.bash
 
echo "Starting Gazebo, ArduPilot SITL and ROS 2..."
 
(
  while true; do
    WINDOW_ID="$(
      DISPLAY=:99 wmctrl -l |
      awk 'tolower($0) ~ /gazebo/ {print $1; exit}'
    )"
 
    if [ -n "$WINDOW_ID" ]; then
      DISPLAY=:99 wmctrl \
        -i \
        -r "$WINDOW_ID" \
        -b add,maximized_vert,maximized_horz
      break
    fi
 
    sleep 1
  done
) &

# exec ros2 launch ardupilot_gz_bringup iris_maze.launch.py \
#   use_gz_sim_server:=true \
#   use_gz_sim_gui:=true \
#   rviz:=false \
#   spawn_robot:=true \
#   use_dds_agent:=true \
#   use_gz_tf:=true \
#   lidar_dim:=2 \
#   gz_args:="--gui-config /workspace/coursework_ws/gazebo_gui.config"

GUI_CONFIG=/workspace/fpv_labs/gazebo_gui.config 
echo "Starting Gazebo GUI with config: $GUI_CONFIG"
 
gz sim -g \
  --gui-config "$GUI_CONFIG" \
>/tmp/gazebo-gui.log 2>&1 &
 
echo "Starting Gazebo server, ArduPilot SITL and ROS 2..."
 
exec ros2 launch ardupilot_gz_bringup iris_maze.launch.py \
  use_gz_sim_server:=true \
  use_gz_sim_gui:=false \
  rviz:=false \
  spawn_robot:=true \
  use_dds_agent:=true \
  use_gz_tf:=true \
  lidar_dim:=2