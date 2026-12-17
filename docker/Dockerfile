# Doublure development environment: Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic
FROM osrf/ros:jazzy-desktop-full
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz ros-jazzy-xacro \
      ros-jazzy-joint-state-publisher ros-jazzy-joint-state-publisher-gui \
      python3-numpy python3-yaml \
      python3-colcon-common-extensions \
      mesa-utils psmisc procps \
    && rm -rf /var/lib/apt/lists/*
RUN echo "source /opt/ros/jazzy/setup.bash" >> /etc/bash.bashrc \
 && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /etc/bash.bashrc
WORKDIR /ws