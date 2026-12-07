FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy

# Install ROS 2 Jazzy Gazebo Harmonic, ros2_control, and system build tools
RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    curl \
    wget \
    sudo \
    mesa-utils \
    libgl1 \
    libegl1 \
    python3-pip \
    python3-colcon-common-extensions \
    python3-rosdep \
    ros-jazzy-ros-gz \
    ros-jazzy-gz-ros2-control \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    && rm -rf /var/lib/apt/lists/*

# Install pin (Pinocchio), osqp, numpy, scipy, matplotlib, and pytest via pip
# (--ignore-installed avoids conflicts with Debian-packaged dist-packages)
RUN pip3 install --no-cache-dir --break-system-packages --ignore-installed \
    pin \
    osqp \
    numpy \
    scipy \
    matplotlib \
    pytest

# Ensure the default 'ubuntu' user (UID 1000) has passwordless sudo
RUN usermod -aG sudo ubuntu \
    && echo "ubuntu ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/ubuntu \
    && chmod 0440 /etc/sudoers.d/ubuntu

# Automatically source ROS 2 Jazzy and workspace overlay in interactive shells
RUN echo "source /opt/ros/jazzy/setup.bash" >> /etc/bash.bashrc \
    && echo "if [ -f /workspaces/space-inchworm-7dof/ros2_ws/install/setup.bash ]; then source /workspaces/space-inchworm-7dof/ros2_ws/install/setup.bash; fi" >> /etc/bash.bashrc

WORKDIR /workspaces/space-inchworm-7dof
USER ubuntu
