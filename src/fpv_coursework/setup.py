from glob import glob

from setuptools import find_packages, setup

package_name = "fpv_coursework"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.rviz")),
        ("share/" + package_name + "/config/scenarios", glob("config/scenarios/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Darvai P.I.",
    maintainer_email="student@lpnu.ua",
    description="Autonomous UAV mission with SLAM, Dijkstra planning and replanning (coursework, variant 7)",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "planner_node = fpv_coursework.ros.planner_node:main",
            "mission_node = fpv_coursework.ros.mission.mission_node:main",
            "obstacle_spawner_node = fpv_coursework.ros.obstacle_spawner_node:main",
        ],
    },
)
