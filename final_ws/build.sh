#!/usr/bin/env bash
# Build helper: use system python (ROS2 Humble's build tools) instead of conda's python3.
set -e
source /opt/ros/humble/setup.bash
export PATH=/usr/bin:$PATH
cd "$(dirname "$0")"
colcon build --symlink-install "$@"
