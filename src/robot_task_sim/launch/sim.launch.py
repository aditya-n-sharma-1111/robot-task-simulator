"""Bring up the simulated cell: robot_state_publisher (URDF from the scenario's
robot parameters), sim_node, and optionally RViz.

  ros2 launch robot_task_sim sim.launch.py rviz:=true realtime_factor:=1.0
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    from robotsim import runner
    from robotsim.robot import RobotConfig
    from robotsim.urdf import make_urdf

    scenario = LaunchConfiguration("scenario").perform(context)
    scn = runner.load_scenario(scenario)
    urdf = make_urdf(RobotConfig.from_dict(scn.get("robot", {})), LaunchConfiguration("tool").perform(context))
    share = get_package_share_directory("robot_task_sim")
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}], output="screen"),
        Node(package="robot_task_sim", executable="sim_node", output="screen",
             parameters=[{"scenario": scenario,
                          "realtime_factor": float(LaunchConfiguration("realtime_factor").perform(context)),
                          "publish_every": 4}]),
        Node(package="rviz2", executable="rviz2", output="log",
             arguments=["-d", os.path.join(share, "rviz", "cell.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ]


def generate_launch_description():
    share = get_package_share_directory("robot_task_sim")
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value=os.path.join(share, "config", "example_cell.yaml")),
        DeclareLaunchArgument("tool", default_value="nutrunner", description="tool drawn in RViz"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("realtime_factor", default_value="0.0",
                              description="0 = as fast as possible; 1.0 = watch in real time"),
        OpaqueFunction(function=_nodes),
    ])
