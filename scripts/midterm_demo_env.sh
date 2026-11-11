#!/usr/bin/env bash
# Source in every demo ROS terminal. Does not start or stop any process.
source /opt/ros/humble/setup.bash
source "$HOME/autoware/install/setup.bash"
midterm_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$midterm_root/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$midterm_root/configs/midterm_demo_dds.xml"
unset midterm_root
