#!/bin/bash
# hold20 을 새 목표로 다시 켬: bash h20_set.sh 485
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
pkill -f "hold2[0].py"; sleep 1.5
setsid python3 -u ~/laser/hold20.py --target ${1:-485} > /tmp/hold20.log 2>&1 < /dev/null &
sleep 5; cat /tmp/hold20.log
