#!/usr/bin/env bash
# Builds the workspace. Needs ROS Noetic (native or the provided Dockerfile).
set -eo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
if [ ! -f /opt/ros/noetic/setup.bash ]; then
  echo "ROS Noetic not found. Use: docker build -t uav-supervisor . (see README)" >&2
  exit 1
fi
source /opt/ros/noetic/setup.bash
DEPS=""
for p in rospy std_msgs nav_msgs sensor_msgs message_generation roslaunch rosbag; do
  rospack find "$p" >/dev/null 2>&1 || DEPS="$DEPS ros-noetic-${p//_/-}"
done
if [ -n "$DEPS" ]; then
  SUDO=""; [ "$(id -u)" -ne 0 ] && SUDO="sudo"
  $SUDO apt-get update && $SUDO apt-get install -y $DEPS
fi
mkdir -p "$ROOT/catkin_ws/src"
ln -sfn "$ROOT/src/sensor_pkg" "$ROOT/catkin_ws/src/sensor_pkg"
ln -sfn "$ROOT/src/uav_supervisor" "$ROOT/catkin_ws/src/uav_supervisor"
chmod +x "$ROOT/src/uav_supervisor/scripts/supervisor_node.py"
cd "$ROOT/catkin_ws"
catkin_make
