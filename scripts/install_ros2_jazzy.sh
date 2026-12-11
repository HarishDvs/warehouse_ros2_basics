#!/usr/bin/env bash
# Install ROS 2 Jazzy on Ubuntu 24.04 (works inside WSL2).
# Same steps as https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
# Run it as your normal user; it asks for your sudo password.
set -euo pipefail

if [ "$(. /etc/os-release && echo "$VERSION_CODENAME")" != "noble" ]; then
  echo "This script expects Ubuntu 24.04 (noble)." >&2
  exit 1
fi

sudo apt update
sudo apt install -y software-properties-common curl locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
sudo add-apt-repository -y universe

# Adds the official ROS 2 apt repository and its signing key.
ROS_APT_SOURCE_VERSION=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F '"tag_name"' | awk -F'"' '{print $4}')
curl -fL -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.noble_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update
sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools
# For project 2 (Gazebo + navigation), add later:
#   sudo apt install -y ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox

sudo rosdep init 2>/dev/null || true
rosdep update

grep -qxF 'source /opt/ros/jazzy/setup.bash' ~/.bashrc \
  || echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc

echo "Done. Open a new terminal, then try: ros2 run demo_nodes_cpp talker"
