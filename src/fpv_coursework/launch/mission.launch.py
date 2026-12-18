"""SLAM, planner, mission and obstacle spawner for one test run.

ros2 launch fpv_coursework mission.launch.py scenario:=t3_static \
    safety_margin:=0.9 run_id:=t5_margin_0.9 rviz:=true

Parameters come from config/variant_7.yaml; the launch arguments below
override the values studied in the experiments. The whole launch stops when
the mission node finishes (after landing or a safe stop).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGUMENTS = {
    "scenario": ("t2_no_obstacle", "t2_no_obstacle | t3_static | t4_dynamic"),
    "run_id": ("manual", "name of the results directory"),
    "results_dir": ("results/runs", "where run directories are created"),
    "algorithm": ("D", "A | B | C | D"),
    "safety_margin": ("0.8", "m"),
    "smoothing_mode": ("until_converged", "none | single | until_converged"),
    "max_speed": ("0.6", "m/s"),
    "waypoint_tolerance": ("0.20", "m"),
    "rviz": ("false", "true: open RViz2 (map, C-space, scan, planned and executed path)"),
}


def generate_launch_description():
    share = get_package_share_directory("fpv_coursework")
    default_params = os.path.join(share, "config", "variant_7.yaml")
    slam_params = os.path.join(share, "config", "slam_toolbox.yaml")
    arg = {name: LaunchConfiguration(name) for name in ARGUMENTS}
    params_file = default_params

    def number(name):
        return ParameterValue(arg[name], value_type=float)

    common = {"run_id": arg["run_id"], "results_dir": arg["results_dir"]}

    slam = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        parameters=[slam_params, {"use_sim_time": True}],
        output="log",
    )
    planner = Node(
        package="fpv_coursework",
        executable="planner_node",
        name="planner_node",
        parameters=[params_file, common, {
            "algorithm": arg["algorithm"],
            "safety_margin": number("safety_margin"),
            "smoothing_mode": arg["smoothing_mode"],
        }],
        output="screen",
    )
    mission = Node(
        package="fpv_coursework",
        executable="mission_node",
        name="mission_node",
        parameters=[params_file, common, {
            "scenario": arg["scenario"],
            "safety_margin": number("safety_margin"),
            "max_speed": number("max_speed"),
            "waypoint_tolerance": number("waypoint_tolerance"),
        }],
        output="screen",
    )
    spawner = Node(
        package="fpv_coursework",
        executable="obstacle_spawner_node",
        name="obstacle_spawner_node",
        parameters=[params_file, {"scenario": arg["scenario"]}],
        output="screen",
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", os.path.join(share, "config", "mission.rviz")],
        parameters=[{"use_sim_time": True}],
        additional_env={"DISPLAY": os.environ.get("DISPLAY", ":99"), "LIBGL_ALWAYS_SOFTWARE": "1"},
        condition=IfCondition(arg["rviz"]),
        output="log",
    )
    stop_all = RegisterEventHandler(
        OnProcessExit(target_action=mission, on_exit=[EmitEvent(event=Shutdown(reason="mission finished"))])
    )
    declarations = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, (default, description) in ARGUMENTS.items()
    ]
    return LaunchDescription(declarations + [slam, planner, mission, spawner, rviz, stop_all])
