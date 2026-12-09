"""Start the official UR ROS 2 driver for a UR5e (URSim or real robot), with our defaults.

  ros2 launch robot_task_sim ur_driver.launch.py                       # URSim at 192.168.56.101
  ros2 launch robot_task_sim ur_driver.launch.py robot_ip:=10.0.0.5    # real robot
  ros2 launch robot_task_sim ur_driver.launch.py use_fake_hardware:=true   # no URSim at all
      (then: ros2 run robot_task_sim ur_bridge --ros-args -p controller:=joint_trajectory_controller)

This only wraps ur_robot_driver/launch/ur_control.launch.py (install: sudo apt install ros-humble-ur).
After it is up, press Play on the External Control program in PolyScope, then run:
  ros2 run robot_task_sim ur_bridge --ros-args -p stage:=pre_insert_pins
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _driver(context):
    ur = get_package_share_directory("ur_robot_driver")
    fake = LaunchConfiguration("use_fake_hardware").perform(context).lower() == "true"
    # The mock arm has no speed-slider signal, so it needs the plain trajectory controller.
    controller = "joint_trajectory_controller" if fake else "scaled_joint_trajectory_controller"
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ur, "launch", "ur_control.launch.py")),
        launch_arguments={
            "ur_type": "ur5e",
            "robot_ip": LaunchConfiguration("robot_ip").perform(context),
            "use_fake_hardware": str(fake).lower(),    # Humble name
            "use_mock_hardware": str(fake).lower(),    # Jazzy name (unused args are ignored)
            "launch_rviz": LaunchConfiguration("launch_rviz").perform(context),
            "initial_joint_controller": controller,
        }.items(),
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_ip", default_value="192.168.56.101", description="URSim default from start_ursim.sh"),
        DeclareLaunchArgument("use_fake_hardware", default_value="false",
                              description="true = ros2_control mock arm, no URSim/robot needed "
                                          "(then run ur_bridge with -p controller:=joint_trajectory_controller)"),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        OpaqueFunction(function=_driver),
    ])
