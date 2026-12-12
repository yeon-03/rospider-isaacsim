#!/bin/bash
# 3r 정책으로 서서 옆걸음 비율(vy_gain) 재기. 카메라 따라가기 켬 (시작 위치 H21=170 H22=320, 환경변수로 바꿈). 끝나면 다리 토크 자동으로 풂
# 사용: bash ~/laser/calib_vy.sh [cmd1=-0.05] [cmd2=+0.05] [dur=2.0]
trap "bash ~/laser/relax_legs.sh >/dev/null 2>&1; echo [끝] 다리 토크 풀림" EXIT
C1=${1:--0.05}; C2=${2:-0.05}; DUR=${3:-2.0}
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
L=~/run_logs; mkdir -p $L
pkill -f cam_track2; pkill -f track_to_plate
cd ~/rl3p && ./walk.sh setup >/dev/null || exit 1
timeout 5 ros2 topic echo --once --no-arr /depth_cam/rgb/image_raw >/dev/null 2>&1 || {
  setsid zsh -ic "ros2 launch peripherals depth_camera.launch.py" > $L/camera.log 2>&1 &
  for i in $(seq 1 8); do timeout 5 ros2 topic echo --once --no-arr /depth_cam/rgb/image_raw >/dev/null 2>&1 && break; done; }
cd ~/aruco_stop && python3 cam_home2.py ${H21:-170} ${H22:-320}
# 카메라 따라가기 (21·22번은 위아래만 -> 좌우 x 측정에는 영향 없음)
python3 -u cam_track2.py --mode run --tilt_id 21 --tilt_sign -1 --tilt2_id 22 --tilt2_sign -1 --split 0.5 --range_ticks 300 --range2_ticks 150 --y_big 0.2 > $L/calib_cam.log 2>&1 &
CAM=$!
cd ~/rl3p
python3 -u deploy_safe.py --mode run --hold --exp 3r --secs 120 --skip --max_idle_s 40 --temp_max 45 > $L/calib_walk.log 2>&1 &
W=$!
for i in $(seq 1 30); do grep -q "정책 시작" $L/calib_walk.log && break; sleep 1; done
sleep 6   # 일어선 뒤 카메라가 태그 찾을 시간
cd ~/aruco_stop
python3 -u align_marker.py --mode calib --axis vy --cmd $C1 --dur $DUR --no_view
python3 -u align_marker.py --mode calib --axis vy --cmd $C2 --dur $DUR --no_view
ros2 topic pub --once /aruco_stop/finish std_msgs/msg/Bool "{data: true}" >/dev/null
wait $W
kill $CAM 2>/dev/null
grep -E "멈춤|온도|배터리|루프 평균" $L/calib_walk.log | tail -4
