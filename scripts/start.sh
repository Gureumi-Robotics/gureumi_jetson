#!/usr/bin/env bash
set -e

cd "$(dirname "$0")/.."

source scripts/ros-env.sh
source install/local_setup.bash
source "$HOME/lidar_ws/install/local_setup.bash"

robot_prefix="$(ros2 pkg prefix gureumi_jetson)"
"$robot_prefix/lib/gureumi_jetson/robot_node" &
robot_pid=$!

trap 'kill "$robot_pid" 2>/dev/null || true' EXIT

ros2 launch sllidar_ros2 sllidar_c1_launch.py