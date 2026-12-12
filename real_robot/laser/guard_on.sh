# 온도 감시를 뒤에서 켬 (50°C 이상이면 바로 토크 풂). 로그 /tmp/temp_guard.log
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
setsid nohup python3 -u ~/laser/temp_guard.py "$@" >> /tmp/temp_guard.log 2>&1 < /dev/null &
sleep 5; cat /tmp/temp_guard.log
