"""Gazebo server with the standard ArduPilot world maze.sdf, the iris drone
with a 2D LiDAR, ArduPilot SITL, the DDS agent and the ROS-Gazebo bridge.

ros2 launch fpv_coursework sim.launch.py [x:=8.4 y:=1.6]

The default start (8.4; 1.6) is the place of the maze where all waypoints of
route R07 are at least 1.1 m away from the walls (see README).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup = get_package_share_directory("ardupilot_gz_bringup")
    ros_gz_sim = get_package_share_directory("ros_gz_sim")
    world = os.path.join(get_package_share_directory("ardupilot_gz_gazebo"), "worlds", "maze.sdf")

    gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": f"-v2 -s -r {world}"}.items(),
    )
    drone = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup, "launch", "robots", "iris_lidar.launch.py")
        ),
        launch_arguments={
            "world_name": "maze",
            "x": LaunchConfiguration("x"),
            "y": LaunchConfiguration("y"),
            "z": "0.2",
            "Y": "0.0",
            "lidar_dim": "2",
            "use_gz_tf": "true",
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("x", default_value="8.4", description="start x in the maze, m"),
        DeclareLaunchArgument("y", default_value="1.6", description="start y in the maze, m"),
        gazebo_server,
        drone,
    ])
