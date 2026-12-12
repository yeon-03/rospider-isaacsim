#!/bin/bash
# 안 움직이고 작은 태그 x z yaw 를 몇 초 재기
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
cd ~/aruco_stop; timeout -s INT ${1:-6} python3 -u align_marker.py --mode watch --no_view 2>&1 | grep -E "^\[" | tail -4
