from glob import glob

from setuptools import setup

package_name = "robot_task_sim"

setup(
    name=package_name,
    version="0.2.0",
    packages=[package_name, "robotsim", "robotsim.tasks"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="robot_task_sim",
    maintainer_email="maintainer@example.com",
    description="MuJoCo-based robot task simulation (cleaning, insertion, bolting) for hardware requirements, on ROS 2.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "sim_node = robot_task_sim.sim_node:main",
        "study_manager = robot_task_sim.study_manager:main",
        "offline = robot_task_sim.offline:main",
        "ur_bridge = robot_task_sim.ur_bridge:main",
    ]},
)
