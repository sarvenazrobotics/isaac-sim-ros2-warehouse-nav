FROM ros:jazzy-ros-base
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
      ros-jazzy-foxglove-bridge ros-jazzy-teleop-twist-keyboard \
      ros-jazzy-xacro ros-jazzy-robot-state-publisher \
      python3-colcon-common-extensions git tmux \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
RUN git clone --depth 1 -b jazzy https://github.com/ros-navigation/navigation2.git src/navigation2 \
    && . /opt/ros/jazzy/setup.sh \
    && colcon build --packages-select nav2_simple_commander
COPY ros_entrypoint.sh /ros_entrypoint.sh
RUN chmod +x /ros_entrypoint.sh
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["sleep", "infinity"]
