#!/bin/bash
# 레이저가 닿는 자리에 로봇을 둔 뒤: 3r 로 일어서서 카메라로 작은 태그를 재고 목표로 저장 (align_target.json) -> 앉음
# align 이 서서 재므로 teach 도 서서 잰다. 끝나면 다리 토크 자동으로 풂.
# 사용: bash ~/laser/teach_stand.sh      (카메라 시작 위치: H21=170 H22=320, 환경변수로 바꿈)
trap "bash ~/laser/relax_legs.sh >/dev/null 2>&1; echo [끝] 다리 토크 풀림" EXIT
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
L=~/run_logs; mkdir -p $L
pkill -f cam_track2; pkill -f track_to_plate
cd ~/rl3p && ./walk.sh setup >/dev/null || exit 1
timeout 5 ros2 topic echo --once --no-arr /depth_cam/rgb/image_raw >/dev/null 2>&1 || {
  setsid zsh -ic "ros2 launch peripherals depth_camera.launch.py" > $L/camera.log 2>&1 < /dev/null &
  for i in $(seq 1 8); do timeout 5 ros2 topic echo --once --no-arr /depth_cam/rgb/image_raw >/dev/null 2>&1 && break; done; }
cd ~/aruco_stop && python3 cam_home2.py ${H21:-170} ${H22:-320}
python3 -u cam_track2.py --mode run --tilt_id 21 --tilt_sign -1 --tilt2_id 22 --tilt2_sign -1 --split 0.5 --range_ticks 300 --range2_ticks 150 --y_big 0.2 > $L/teach_cam.log 2>&1 &
CAM=$!
cd ~/rl3p
python3 -u deploy_safe.py --mode run --hold --exp 3r --secs 60 --skip --max_idle_s 30 --temp_max 45 > $L/teach_walk.log 2>&1 &
W=$!
for i in $(seq 1 30); do grep -q "정책 시작" $L/teach_walk.log && break; grep -q "안 일어섬" $L/teach_walk.log && break; sleep 1; done
grep -q "정책 시작" $L/teach_walk.log || { echo "[실패] 안 일어섬:"; tail -3 $L/teach_walk.log; kill $CAM; exit 1; }
sleep 6   # 카메라가 태그 찾을 시간
cd ~/aruco_stop
python3 -u align_marker.py --mode teach --no_view
ros2 topic pub --once /aruco_stop/finish std_msgs/msg/Bool "{data: true}" >/dev/null
wait $W
kill $CAM 2>/dev/null
grep -E "멈춤|온도|배터리" $L/teach_walk.log | tail -3
