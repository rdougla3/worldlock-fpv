#!/usr/bin/env bash
set -euo pipefail

echo "[ar_fpv] Milestone 3 Step 1/2 (sudo): Installing ROS 2 Jazzy + system tools on Ubuntu 24.04 (noble)..."

sudo apt-get update
sudo apt-get install -y \
  software-properties-common \
  curl \
  wget \
  unzip \
  python3-venv \
  python3-pip \
  libncurses6 \
  libtinfo6

if [ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]; then
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
fi

ROS_LIST="/etc/apt/sources.list.d/ros2.list"
if [ ! -f "${ROS_LIST}" ]; then
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" \
    | sudo tee "${ROS_LIST}" > /dev/null
fi

sudo apt-get update
sudo apt-get install -y \
  ros-jazzy-ros-base \
  ros-jazzy-rmw-fastrtps-cpp \
  ros-jazzy-rmw-cyclonedds-cpp \
  ros-jazzy-sensor-msgs \
  ros-jazzy-geometry-msgs \
  ros-jazzy-nav-msgs \
  python3-colcon-common-extensions

echo "[ar_fpv] ROS 2 Jazzy installed! Next run (no sudo needed): ./scripts/setup_milestone3_sitl_userspace.sh"
