#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
if [ "$1" = "ros2" ] && [ "$2" = "launch" ]; then
  exec "$@" robots:=${ROBOTS} port:=${PORT} sim_speed:=${SIM_SPEED:-3} layout:=${LAYOUT:-warehouse}
fi
exec "$@"
