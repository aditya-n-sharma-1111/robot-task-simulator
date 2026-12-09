# ROS 2 + robot_task_sim (UR5e). Build:   docker build -t robot_task_sim .
#   Humble instead of Jazzy:              docker build --build-arg ROS_DISTRO=humble -t robot_task_sim .
# Run study: docker run --rm -v $PWD/out:/out robot_task_sim \
#              ros2 launch robot_task_sim study.launch.py out_dir:=/out
ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}-ros-base
ARG ROS_DISTRO
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-pip python3-numpy python3-yaml \
      ros-${ROS_DISTRO}-robot-state-publisher ros-${ROS_DISTRO}-xacro \
      ros-${ROS_DISTRO}-control-msgs ros-${ROS_DISTRO}-trajectory-msgs \
    && rm -rf /var/lib/apt/lists/*
# Ubuntu 24.04 (Jazzy) needs --break-system-packages, 22.04 (Humble) does not know the flag
RUN pip3 install --break-system-packages mujoco trimesh cryptography || pip3 install mujoco trimesh cryptography
WORKDIR /ws
COPY src ./src
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && colcon build --symlink-install
# rviz2 is not in ros-base; for RViz use your host's ROS install and launch with rviz:=false here.
ENV ROS_DISTRO=${ROS_DISTRO}
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash && source /ws/install/setup.bash" >> /root/.bashrc
ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/$ROS_DISTRO/setup.bash && source /ws/install/setup.bash && exec \"$@\"", "--"]
CMD ["ros2", "launch", "robot_task_sim", "study.launch.py", "out_dir:=/out"]
