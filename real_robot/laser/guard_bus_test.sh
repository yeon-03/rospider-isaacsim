# 온도 감시가 걷기 코드의 서보 통신을 방해하는지: deploy_safe dry 를 감시 끔/켬으로 15초씩
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
cd ~/rl3p
pkill -f temp_guard.py; sleep 1
echo "== 감시 끔"; timeout 60 python3 -u deploy_safe.py --mode dry --exp 3r --secs 15 --skip 2>&1 | grep -E "멈춤|루프 평균|응답"
bash ~/laser/guard_on.sh >/dev/null
echo "== 감시 켬"; timeout 60 python3 -u deploy_safe.py --mode dry --exp 3r --secs 15 --skip 2>&1 | grep -E "멈춤|루프 평균|응답"
tail -3 /tmp/temp_guard.log
