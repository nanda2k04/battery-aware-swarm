#!/bin/bash
# Launch the swarm headless, run the handoff smoke test, tear down.
# Docker (defaults): /ws/scripts/smoke.sh
# Native:            ROS_DISTRO=jazzy WS=$PWD scripts/smoke.sh   (SWARM_PARAMS=typed_fleet=1,... for options)
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
WS=${WS:-/ws}
source $WS/install/setup.bash
ros2 launch battery_swarm swarm.launch.py robots:=${ROBOTS:-18} port:=${PORT:-8080} ${SWARM_PARAMS:+swarm_params:=$SWARM_PARAMS} > /tmp/launch.log 2>&1 &
LAUNCH=$!
sleep 12
python3 $WS/scripts/smoke_test.py ${MIN_ROBOTS:-15}
RC=$?
kill -TERM $LAUNCH; sleep 3; kill -KILL $LAUNCH 2>/dev/null; pkill -f "lib/battery_swarm/" 2>/dev/null; true
exit $RC
