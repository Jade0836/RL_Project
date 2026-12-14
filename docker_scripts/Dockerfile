FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8 \
    HOME=/root \
    ROS_DISTRO=humble

WORKDIR /root

RUN echo 'Acquire::Retries "5";' > /etc/apt/apt.conf.d/80retries

RUN apt-get update && apt-get install -y --no-install-recommends \
    lsb-release \
    gnupg \
    curl \
    wget \
    build-essential \
    libeigen3-dev \
    python3-pip \
    python3-numpy \
    python3-opencv \
    python3-colcon-common-extensions \
    python3-vcstool \
    locales \
    git \
    && locale-gen en_US.UTF-8 \
    && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update -o Acquire::Retries=5 && apt-get install -y --no-install-recommends \
    ros-humble-rclcpp \
    ros-humble-rclcpp-action \
    ros-humble-rclpy \
    ros-humble-sensor-msgs \
    ros-humble-std-msgs \
    ros-humble-nav-msgs \
    ros-humble-control-msgs \
    ros-humble-geometry-msgs \
    ros-humble-trajectory-msgs \
    ros-humble-std-srvs \
    ros-humble-tf2 \
    ros-humble-tf2-ros \
    ros-humble-urdf \
    ros-humble-urdf-launch \
    ros-humble-xacro \
    ros-humble-joint-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-rviz2 \
    ros-humble-robot-state-publisher \
    ros-humble-ros-gz \
    ros-humble-ros-gz-sim \
    ros-humble-ros-gz-bridge \
    ros-humble-ros-gz-image \
    ros-humble-ros-gz-interfaces \
    ros-humble-ign-ros2-control \
    ros-humble-gz-ros2-control \
    ros-humble-controller-manager \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-joint-state-broadcaster \
    ros-humble-realtime-tools \
    liborocos-kdl-dev \
    ros-humble-kdl-parser \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-robot-localization \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-slam-toolbox \
    ros-humble-teleop-twist-keyboard \
    && rm -rf /var/lib/apt/lists/*

RUN mkdir -p /root/ros2_ws/src
COPY tmp_sources/ /root/ros2_ws/src/
WORKDIR /root/ros2_ws

RUN /bin/bash -lc "source /opt/ros/${ROS_DISTRO}/setup.bash \
    && cd /root/ros2_ws \
    && colcon build --symlink-install"

RUN cat <<'EOF' > /entrypoint.sh
#!/bin/bash
source /opt/ros/humble/setup.bash
if [ -f /root/ros2_ws/install/setup.bash ]; then
    source /root/ros2_ws/install/setup.bash
fi
export IGN_GAZEBO_RESOURCE_PATH="/root/ros2_ws/install/rad_check_description/share/rad_check_description/models:/root/ros2_ws/install/ros2_fra2mo/share/ros2_fra2mo/models:/root/ros2_ws/install/iiwa_description/share:${IGN_GAZEBO_RESOURCE_PATH}"
export GZ_SIM_RESOURCE_PATH="${IGN_GAZEBO_RESOURCE_PATH}:${GZ_SIM_RESOURCE_PATH}"
export ROS_DOMAIN_ID=97
exec "$@"
EOF
RUN chmod +x /entrypoint.sh

RUN cat <<'EOF' >> /root/.bashrc
source /opt/ros/humble/setup.bash
if [ -f /root/ros2_ws/install/setup.bash ]; then
    source /root/ros2_ws/install/setup.bash
fi
export IGN_GAZEBO_RESOURCE_PATH="/root/ros2_ws/install/rad_check_description/share/rad_check_description/models:/root/ros2_ws/install/ros2_fra2mo/share/ros2_fra2mo/models:/root/ros2_ws/install/iiwa_description/share:${IGN_GAZEBO_RESOURCE_PATH}"
export GZ_SIM_RESOURCE_PATH="${IGN_GAZEBO_RESOURCE_PATH}:${GZ_SIM_RESOURCE_PATH}"
export ROS_DOMAIN_ID=97
EOF

ENTRYPOINT ["/entrypoint.sh"]
WORKDIR /root/ros2_ws
CMD ["/bin/bash", "-i"]
