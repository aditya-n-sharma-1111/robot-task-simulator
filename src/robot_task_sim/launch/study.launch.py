"""Full requirements study over ROS 2: sim + study_manager, report written to out_dir.

  ros2 launch robot_task_sim study.launch.py out_dir:=~/rts_out trials:=8
  ros2 launch robot_task_sim study.launch.py rviz:=true realtime_factor:=1.0 trials:=0 sweeps:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("robot_task_sim")
    scenario = LaunchConfiguration("scenario")
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value=os.path.join(share, "config", "example_cell.yaml")),
        DeclareLaunchArgument("out_dir", default_value="robot_task_sim_out"),
        DeclareLaunchArgument("trials", default_value="-1"),
        DeclareLaunchArgument("sweeps", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("realtime_factor", default_value="0.0"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "sim.launch.py")),
            launch_arguments={"scenario": scenario, "rviz": LaunchConfiguration("rviz"),
                              "realtime_factor": LaunchConfiguration("realtime_factor")}.items()),
        Node(package="robot_task_sim", executable="study_manager", output="screen",
             parameters=[{"scenario": scenario,
                          "out_dir": LaunchConfiguration("out_dir"),
                          "trials": ParameterValue(LaunchConfiguration("trials"), value_type=int),
                          "sweeps": ParameterValue(LaunchConfiguration("sweeps"), value_type=bool),
                          "auto_start": True}]),
    ])
