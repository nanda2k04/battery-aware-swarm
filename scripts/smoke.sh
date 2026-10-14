#!/bin/bash
# Launch the swarm headless, run the handoff smoke test, tear down.
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
ros2 launch battery_swarm swarm.launch.py robots:=${ROBOTS:-18} > /tmp/launch.log 2>&1 &
LAUNCH=$!
sleep 12
python3 /ws/scripts/smoke_test.py
RC=$?
kill -TERM $LAUNCH; sleep 3; kill -KILL $LAUNCH 2>/dev/null; pkill -f battery_swarm 2>/dev/null; true
exit $RC
