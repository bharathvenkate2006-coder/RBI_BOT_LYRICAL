#!/usr/bin/env bash
# Installs what rbi_bot needs on Ubuntu 26.04 with ROS 2 Lyrical and Gazebo Jetty. ROS 2 itself must be installed before.
set -euo pipefail
. /etc/os-release
[ "$VERSION_ID" = 26.04 ] || { echo "This needs Ubuntu 26.04, not $VERSION_ID"; exit 1; }
[ -f /opt/ros/lyrical/setup.bash ] || { echo "Install ROS 2 Lyrical first: https://docs.ros.org/en/lyrical/Installation.html"; exit 1; }
packages=(
  libeigen3-dev python3-colcon-common-extensions python3-numpy python3-scipy python3-pil python3-opencv python3-yaml
  # simulation and model
  ros-lyrical-ros-gz ros-lyrical-compressed-image-transport ros-lyrical-robot-state-publisher ros-lyrical-rviz2 ros-lyrical-tf2-ros ros-lyrical-xacro
  # odometry, mapping, navigation
  ros-lyrical-robot-localization ros-lyrical-imu-filter-madgwick ros-lyrical-rtabmap-ros
  ros-lyrical-slam-toolbox ros-lyrical-navigation2 ros-lyrical-nav2-bringup ros-lyrical-twist-mux
  # arm
  ros-lyrical-ros2-control ros-lyrical-ros2-controllers
  ros-lyrical-moveit ros-lyrical-joint-state-publisher
)
sudo apt-get update
sudo apt-get install -y "${packages[@]}"
missing=0
for p in "${packages[@]}"; do
  dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q 'install ok installed' || { echo "MISSING: $p"; missing=1; }
done
[ $missing = 0 ] && echo "ALL PACKAGES INSTALLED" || exit 1
