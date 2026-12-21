#!/bin/bash
# 마커 보고 접근(track_to_plate) -> 위치 보정(align_marker) -> 천천히 앉기
# 보행은 deploy_safe.py --hold 하나로 끝까지 (정지 신호에 안 끝나고, 보정 끝 finish 신호에 앉음)
# run_full3.sh: run_full2 + teach 없이 태그 정면·가운데로 맞춤 (6번째 값 = 목표 거리 m, 비우면 teach 값). 원래 run_full2.sh: run_full.sh 와 같고, 카메라를 21번+22번 두 관절로 따라가게 한 것 (cam_home2.py, cam_track2.py)
# 사용법: bash ~/run_full2.sh [정지거리] [tilt_sign] [정책] [tilt2_sign] [22번 몫]
#   예) bash ~/run_full2.sh 0.47 -1 3p 1 0.5
# 22번 시작 위치: H22 를 비워 두면 지금 자리에 고정. 숫자를 넣으면 그 위치로.
export NO_VIEW=1
STOP=${1:-0.47}; TS=${2:--1}; EXP=${3:-3p}; TS2=${4:--1}; SPLIT=${5:-0.5}; ZT=${6:-}   # 비우면 teach 거리 (align_target.json)
H21=${H21:-92}; H22=${H22:-}   # 환경변수로 바꿀 수 있음
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
L=~/run_logs; mkdir -p $L

# 대시보드: DASH=1 일 때만 켬 (로봇을 다른 조도 쓰므로 기본은 안 켬. 노트북의 rospider_demo.sh 가 DASH=1 로 실행)
if [ "${DASH:-0}" = 1 ] && [ -f ~/dashboard/dashboard.py ] && ! pgrep -f "dashboard/dashboard.py" >/dev/null; then
  setsid python3 ~/dashboard/dashboard.py > ~/run_logs/dashboard.log 2>&1 < /dev/null &
  echo "[준비] 대시보드 켬: http://$(hostname -I | awk '{print $1}'):8765"
fi

pkill -f xf_mic
cd ~/rl3p && ./walk.sh setup || { echo "walk.sh setup 실패"; exit 1; }
ros2 daemon stop >/dev/null 2>&1; ros2 daemon start >/dev/null 2>&1   # stop_ros 뒤 데몬이 망가져 ros2 topic 이 바로 실패함 (2026-12-18)

cam_ok(){ timeout 5 ros2 topic echo --once --no-arr /depth_cam/rgb/image_raw >/dev/null 2>&1; }
if ! cam_ok; then
  echo "[준비] 카메라 켜는 중 (최대 40초)..."
  pkill -f depth_camera; pkill -f aurora; sleep 1
  setsid zsh -ic "ros2 launch peripherals depth_camera.launch.py" > $L/camera.log 2>&1 &
  for i in $(seq 1 8); do cam_ok && break; done
fi
cam_ok || { echo "[실패] 카메라 영상이 안 들어옴"; exit 1; }
echo "[준비] 카메라 OK"

cd ~/aruco_stop
pkill -f cam_track; python3 cam_home2.py $H21 $H22
python3 -u cam_track2.py --mode run --tilt_id 21 --tilt_sign $TS --tilt2_id 22 --tilt2_sign $TS2 --split $SPLIT --range_ticks 300 --range2_ticks 150 --y_big 0.2 --pan_center 500 > $L/cam_track.log 2>&1 &
CAM=$!
sleep 2
kill -0 $CAM 2>/dev/null || { echo "[실패] 카메라 따라가기 멈춤:"; tail -5 $L/cam_track.log; exit 1; }
echo "[준비] 카메라 따라가기 OK (21번+22번, 22번 몫 $SPLIT)"

cd ~/rl3p
python3 -u deploy_safe.py --mode run --hold --exp $EXP --secs 300 --skip --max_idle_s 40 $WALK_ARGS > $L/walk.log 2>&1 &   # WALK_ARGS: 보행 옵션 더하기 (예: --bat_start 0)
WALK=$!
echo "[준비] 일어서는 중... (배터리·온도 점검 포함)"
for i in $(seq 1 80); do
  grep -q "정책 시작" $L/walk.log && break
  kill -0 $WALK 2>/dev/null || { echo "[실패] 보행 코드가 멈춤:"; tail -8 $L/walk.log; kill $CAM; exit 1; }
  sleep 0.5
done
grep -E "배터리|온도|기본자세 오차" $L/walk.log
grep -q "정책 시작" $L/walk.log || { echo "[실패] 정책 시작 안 됨"; kill -INT $WALK; kill $CAM; exit 1; }

stop_all(){
  kill -TERM $CAM 2>/dev/null
  kill -0 $WALK 2>/dev/null && kill -INT $WALK
  wait $WALK 2>/dev/null
  echo "----- 보행 결과 -----"; grep -E "멈춤|온도\] 끝난|배터리\] 끝난|루프 평균" $L/walk.log
}
trap 'echo; echo "[Ctrl+C] 정지 -> 천천히 앉음"; stop_all; exit 130' INT

cd ~/aruco_stop
if [ -n "$SKIP_TRACK" ]; then   # 이미 판 앞에 둔 경우: 걷기 없이 카메라가 작은 태그를 잡을 시간만 주고 보정으로
  echo "===== 1단계 건너뜀 (SKIP_TRACK) ====="; sleep 3
  # 카메라가 작은 태그(ID 1)를 잡을 때까지 (큰 태그만 잡고 넘어가면 보정이 "태그 안 보임", 2026-12-14)
  for i in $(seq 1 60); do tail -1 $L/cam_track.log | grep -q "작은 ID" && break; sleep 0.5; done
  echo "[준비] 카메라: $(tail -1 $L/cam_track.log)"
else
echo "===== 1단계: 마커 보고 접근 (정지 $STOP m) ====="
python3 -u track_to_plate.py --mode run --big_len 0.15 --stop_m $STOP --switch_max_m 0.65 --near_stop_m 0.55 --lost_grace_s 1.0 --lost_hold_s 8 --search_s 20
if [ $? -ne 0 ]; then
  echo "[1단계 실패] 보정 안 하고 앉음"; stop_all; exit 1
fi
fi

echo "===== 2단계: 위치 보정 ====="
kill -TERM $CAM 2>/dev/null; sleep 1        # 카메라 각도를 지금 그대로 고정
python3 -u align_marker.py --mode align --finish --center ${ZT:+--z_target $ZT} $ALIGN_ARGS   # 예: ALIGN_ARGS="--tol_z 1.0" 이면 거리 보정 안 함
sleep 1
stop_all
echo "[끝] 기록: $L/walk.log, ~/aruco_stop/logs/align_summary.csv"
