#!/bin/bash

# Xac dinh duong dan workspace
MECANUM_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

# ROS 2 Humble
source /opt/ros/humble/setup.bash

# Workspace Mecanum
source "$MECANUM_WS/install/setup.bash"

# Domain mo phong, tach khoi robot that
export ROS_DOMAIN_ID=31
export ROS_LOCALHOST_ONLY=1

# Gazebo model path
export GAZEBO_MODEL_PATH="$MECANUM_WS/src${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"

# Gazebo plugin path
export GAZEBO_PLUGIN_PATH="$MECANUM_WS/install/mecanum_visual_animator/lib${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"

echo "=================================="
echo " MECANUM ROBOT SIMULATION"
echo "=================================="
echo "Workspace : $MECANUM_WS"
echo "ROS_DOMAIN_ID : $ROS_DOMAIN_ID"
echo "ROS_LOCALHOST_ONLY : $ROS_LOCALHOST_ONLY"
