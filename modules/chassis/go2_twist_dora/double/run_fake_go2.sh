#!/bin/bash
# Launcher of the fake Go2 (fake_go2_twist.py) for the conformance kit: robots/_drivers/go2_twist.yaml double.program.
# The tool runs a .py double with its own python3 (the dora venv, Python 3.11), which has no rclpy; this script leaves
# the venv and runs the system Python 3.10 with ROS Humble and the Unitree message packages. The link is always this
# directory's cyclonedds_lo.xml (loopback only), whatever the caller's environment says; the domain is an argument.
# Paths: GO2_ROS_SETUP (default /opt/ros/humble/setup.bash), GO2_WS_SETUP (default the Go2 workspace's install).
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP="${GO2_ROS_SETUP:-/opt/ros/humble/setup.bash}"
WS_SETUP="${GO2_WS_SETUP:-/home/demo/Public/go2_project/go2_ws/install/setup.bash}"
unset VIRTUAL_ENV PYTHONNOUSERSITE PYTHONPATH PYTHONHOME
PATH="$(printf '%s' "$PATH" | tr ':' '\n' | grep -v -e '/\.venv/' -e '^$' | paste -sd: -)"
export PATH
for v in $(env | grep -oE '^(ROS_[A-Z_]*|AMENT_[A-Z_]*|COLCON_[A-Z_]*|CYCLONEDDS_[A-Z_]*|RMW_[A-Z_]*)='); do
  unset "${v%=}"
done
# shellcheck disable=SC1090
source "$ROS_SETUP" >&2
# shellcheck disable=SC1090
source "$WS_SETUP" >&2
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HERE/cyclonedds_lo.xml"
# --launcher: the tool looks for a left-over double by this script's name in the process's arguments
exec /usr/bin/python3 "$HERE/fake_go2_twist.py" --launcher "$0" "$@"
