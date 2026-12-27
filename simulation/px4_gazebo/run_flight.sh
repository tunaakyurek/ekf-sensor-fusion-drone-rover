#!/usr/bin/env bash
# Start one simulated flight. All arguments are passed on to roslaunch, for example
#   ./run_flight.sh world:=calm gui:=false
#   ./run_flight.sh drive_autopilot:=true
#
# Expects ROS Noetic, a built catkin workspace that contains px4_gazebo_sim, and
# PX4 built for software-in-the-loop. Set CATKIN_WS and PX4_DIR if they are elsewhere.
set -eo pipefail

CATKIN_WS="${CATKIN_WS:-$HOME/catkin_ws}"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
GAZEBO_TOOLS="$PX4_DIR/Tools/simulation/gazebo-classic"

if pgrep -x gzserver > /dev/null || pgrep -x px4 > /dev/null; then
    echo "Gazebo or PX4 is still running. Close it first, or the vehicle cannot be created." >&2
    exit 1
fi

source /opt/ros/noetic/setup.bash
source "$CATKIN_WS/devel/setup.bash"
source "$GAZEBO_TOOLS/setup_gazebo.bash" "$PX4_DIR" "$PX4_DIR/build/px4_sitl_default" > /dev/null
export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$PX4_DIR:$GAZEBO_TOOLS/sitl_gazebo-classic"

roslaunch px4_gazebo_sim eskf_flight.launch "$@"
