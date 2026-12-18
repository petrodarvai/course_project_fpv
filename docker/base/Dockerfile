FROM ros:humble-ros-base-jammy
 
ENV DEBIAN_FRONTEND=noninteractive
ENV GZ_VERSION=harmonic
 
SHELL ["/bin/bash", "-c"]
 
# Basic tools
RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    curl \
    git \
    gnupg \
    lsb-release \
    wget \
    build-essential \
    default-jre \
    python3-pip \
    python3-vcstool \
    python3-colcon-common-extensions \
    python3-rosdep \
&& rm -rf /var/lib/apt/lists/*
 
# Gazebo repository
RUN curl -fsSL \
https://packages.osrfoundation.org/gazebo.gpg \
    -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
&& echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
> /etc/apt/sources.list.d/gazebo-stable.list
 
# Gazebo Harmonic
RUN apt-get update && apt-get install -y --no-install-recommends \
    gz-harmonic \
&& rm -rf /var/lib/apt/lists/*
 
# rosdep rules for Humble + Harmonic
RUN wget \
https://raw.githubusercontent.com/osrf/osrf-rosdep/master/gz/00-gazebo.list \
    -O /etc/ros/rosdep/sources.list.d/00-gazebo.list \
&& rosdep update --rosdistro humble
 
# ArduPilot workspace
WORKDIR /opt/ardu_ws
 
# ArduPilot, ardupilot_gz, ros_gz, Micro ROS Agent and other packages
RUN mkdir -p src \
&& vcs import \
       --input https://raw.githubusercontent.com/ArduPilot/ardupilot_gz/main/ros2_gz.repos \
       --recursive \
       src
 
# Fix for the broken Micro-XRCE-DDS-Agent URL
RUN python3 - <<'PY'
from pathlib import Path
import re
 
host = "https://github.com"
repository = host + "/eProsima/Micro-XRCE-DDS-Agent.git"
 
pattern = re.compile(
    r"\[" + re.escape(repository) + r"\]"
    r"\(" + re.escape(repository) + r'\s+"[^"]+"\)'
)
 
for path in Path("/opt/ardu_ws/src").rglob("*"):
    if not path.is_file():
        continue
 
    try:
        content = path.read_text()
    except UnicodeDecodeError:
        continue
 
    fixed = pattern.sub(repository, content)
 
    if fixed != content:
        path.write_text(fixed)
        print(f"Fixed URL in: {path}")
PY
 
RUN apt-get update \
&& source /opt/ros/humble/setup.bash \
&& rosdep install \
       --from-paths src \
       --ignore-src \
       --rosdistro humble \
       -r \
       -y \
&& rm -rf /var/lib/apt/lists/*
 
# ArduPilot DDS interface generator
RUN git clone \
    --recurse-submodules \
    --branch v4.7.0 \
    "https://github.com/ArduPilot/Micro-XRCE-DDS-Gen.git" \
    /opt/Micro-XRCE-DDS-Gen \
    && cd /opt/Micro-XRCE-DDS-Gen \
    && ./gradlew assemble
 
ENV PATH="/opt/Micro-XRCE-DDS-Gen/scripts:${PATH}"
 
# Build ArduPilot SITL
RUN python3 -m pip install --no-cache-dir pexpect MAVProxy future

RUN source /opt/ros/humble/setup.bash \
&& colcon build \
       --symlink-install \
       --executor sequential \
       --event-handlers console_direct+ \
       --packages-up-to ardupilot_sitl \
       --cmake-args \
         -DBUILD_TESTING=OFF \
         -DCMAKE_BUILD_TYPE=Release

# Build the ArduPilot and Gazebo integration
RUN source /opt/ros/humble/setup.bash \
&& source /opt/ardu_ws/install/setup.bash \
&& colcon build \
       --symlink-install \
       --executor sequential \
       --event-handlers console_direct+ \
       --packages-up-to ardupilot_gz_bringup \
       --cmake-args \
         -DBUILD_TESTING=OFF \
         -DCMAKE_BUILD_TYPE=Release
 
# Source ROS and the workspace automatically
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc \
&& echo "source /opt/ardu_ws/install/setup.bash" >> /root/.bashrc \
&& echo "export GZ_VERSION=harmonic" >> /root/.bashrc

ENV GZ_SIM_RESOURCE_PATH="/opt/ardu_ws/install/ardupilot_gazebo/share/ardupilot_gazebo/models:/opt/ardu_ws/install/ardupilot_gz_description/share/ardupilot_gz_description/models:/opt/ardu_ws/install/ardupilot_gz_gazebo/share/ardupilot_gz_gazebo/worlds"
ENV SDF_PATH="/opt/ardu_ws/install/ardupilot_gazebo/share/ardupilot_gazebo/models:/opt/ardu_ws/install/ardupilot_gz_description/share/ardupilot_gz_description/models"
 
# Fix model URIs for sdformat_urdf
RUN grep -RIlF \
      --exclude-dir=".git" \
      "package://ardupilot_gazebo/models/" \
      /opt/ardu_ws/src \
      /opt/ardu_ws/install \
      2>/dev/null \
      | xargs -r sed -i \
          's|package://ardupilot_gazebo/models/|model://|g'
 
# Virtual display and browser access to the Gazebo GUI
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ros-humble-slam-toolbox \
        xvfb \
        x11vnc \
        x11-utils \
        fluxbox \
        novnc \
        websockify \
        dbus-x11 \
        mesa-utils \
        wmctrl \
    && rm -rf /var/lib/apt/lists/*
 
COPY start-fpv.sh /usr/local/bin/start-fpv.sh
 
RUN chmod +x /usr/local/bin/start-fpv.sh

WORKDIR /workspace
 
CMD ["bash"]
