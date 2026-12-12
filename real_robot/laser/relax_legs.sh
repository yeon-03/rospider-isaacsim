# 실행 중인 걷기·추적을 끄고 다리(1~18) 토크를 푼 뒤 서보 노드를 다시 켠다
# button_scan.py(부팅 때 자동 실행)가 /dev/rrc 를 잡고 있어 --force 필요
pkill -f track_to_plate; pkill -f cam_track2; pkill -f deploy_safe; pkill -f align_marker
pkill -f "ros2 launch ros_robot_controller"; pkill -f "lib/ros_robot_controller/ros_robot_controller"; sleep 2
timeout 30 python3 ~/unload.py --off --yes --force --ids 1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18 < /dev/null 2>&1 | grep -E "완료|실패|거부"
cd ~/rl3p && ./walk.sh setup
