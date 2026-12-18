# Coursework image. Based on the lab 2 image (Gazebo Harmonic, ArduPilot SITL,
# ROS 2 Humble, ardupilot_gz, slam_toolbox, noVNC); adds only the coverage
# tools for the unit tests. Build the base first, once:
#   docker build -t fpv-coursework:ardupilot docker/base
ARG BASE_IMAGE=fpv-coursework:ardupilot
FROM ${BASE_IMAGE}

RUN python3 -m pip install --no-cache-dir "coverage==7.6.1" "pytest-cov==5.0.0"

ENV GZ_VERSION=harmonic
WORKDIR /workspace/coursework
CMD ["bash", "/workspace/coursework/docker/start-sim.sh"]
