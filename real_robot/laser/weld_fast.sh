#!/bin/bash
# weld_fast.sh - weld_full.sh 와 같은 흐름인데 '보행 끝 -> 레이저 긋기' 사이 대기를 줄인 판 (weld_full.sh 는 그대로 둠)
#   바뀐 점
#   - 다리 토크를 ROS 토픽으로 풂 (relax_legs_topic.py): 서보 노드·카메라·온도 감시를 안 끔
#     -> 카메라 다시 켜기(최대 40초), 온도 감시 재시작(sleep 5) 없어짐
#     서보 노드가 없으면 기존 relax_legs.sh 로 자동 진행. 다리 명령 프로그램이 안 끝나면 토크 안 풀고 중단
#   - 카메라는 꺼져 있을 때만 cam_snap.sh
#   - REC=1: 기록 프로그램을 토크 푸는 동안 미리 켜 두고, 긋기 직전에 /tmp/rec_go 로 시작 (sleep 2 없어짐)
#   - 단계마다 시각 기록 -> ~/run_logs/weld_fast_times.log (전환 시간 비교용)
# 사용 (로봇): bash ~/laser/weld_fast.sh     옵션은 weld_full.sh 와 같음 (H21, H22, ALIGN_ARGS, REC, LINE_ARGS, MIN_V, SKIP_TRACK)
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
L=~/run_logs; mkdir -p $L
MIN_V=${MIN_V:-11.4}
S=$(date +%s%N); TL=$L/weld_fast_times.log
RUN="===== $(date '+%F %T') weld_fast ====="; echo "$RUN" >> $TL
T(){ awk -v ms=$(( ($(date +%s%N) - S) / 1000000 )) -v t="$(date +%T)" -v m="$*" 'BEGIN{printf "[시각] %s  +%6.1fs  %s\n", t, ms/1000, m}' | tee -a $TL; }

bat(){ timeout 5 ros2 topic echo --once /ros_robot_controller/battery 2>/dev/null | grep -oE "[0-9]+" | head -1; }
mv=$(bat)
if [ -z "$mv" ] || [ "$mv" -lt $(python3 -c "print(int($MIN_V*1000))") ]; then
  echo "[중단] 배터리 ${mv:-?} mV < ${MIN_V} V: 충전 후 다시"; exit 1
fi
echo "[준비] 배터리 $mv mV" | tee -a $TL

guard(){ pkill -f temp_guard.py; bash ~/laser/guard_on.sh >/dev/null; echo "[준비] 온도 감시 켬 (50°C 이상 바로 토크 풂)"; }

T "시작"
echo "===== 1~2단계: 걷기 + 위치 보정 ====="
guard
[ -n "$SKIP_TRACK" ] && : ${H21:=200} ${H22:=370}
ZT=${ZT:-0.30}; TOL_Z=${TOL_Z:-0.05}   # 목표 거리 [m], 거리 허용 오차 [m]. 가까이 붙을 때: ZT=0.27 TOL_Z=0.015
echo "[준비] 목표 거리 ${ZT} m (허용 ±${TOL_Z} m)" | tee -a $TL
H21=${H21:-450} H22=${H22:-520} ALIGN_ARGS="${ALIGN_ARGS:---tol_z $TOL_Z --max_iter 12 --pan19}" \
  bash ~/aruco_stop/run_full3.sh 0.30 -1 3r -1 0.5 $ZT 2>&1 | tee $L/weld_full_walk.log
RES=$(grep -E "^\[align\] (끝|.*19번)" $L/weld_full_walk.log | tail -1)
echo "[보정 결과] ${RES:-없음}"
T "보행·보정 끝 (앉음)"
OK=0; echo "$RES" | grep -qE "^\[align\] (끝: )?맞음" && OK=1

# 기록 프로그램 미리 켜기 (토크 푸는 동안 로딩)
if [ "$REC" = 1 ] && [ $OK = 1 ]; then
  rm -f /tmp/rec_go
  EP=~/laser/dataset/ep_$(date +%Y%m%d_%H%M%S)
  python3 -u ~/laser/rec_episode_wait.py $EP > /tmp/rec.log 2>&1 & RP=$!
fi

echo "===== 3단계: 다리 토크 풀기 ====="
python3 -u ~/laser/relax_legs_topic.py; RC=$?
if [ $RC = 4 ]; then
  echo "[중단] 다리 명령 프로그램이 안 끝나서 토크를 안 풂 -> 로봇 상태를 눈으로 확인할 것"
  [ -n "$RP" ] && kill -INT $RP; exit 1
elif [ $RC != 0 ]; then
  echo "[전환] 토픽 방식 실패 (코드 $RC) -> 기존 relax_legs.sh (서보 노드 재시작, 카메라 꺼짐)"
  [ -n "$RP" ] && { kill -INT $RP; wait $RP; rm -rf $EP; RP=; }
  pkill -f temp_guard.py; bash ~/laser/relax_legs.sh; guard
  SLOW=1
fi
T "다리 토크 풂"
if [ $OK != 1 ]; then
  echo "[중단] 보정이 안 끝남 -> 레이저 안 긋고 끝 (기록 $L/weld_full_walk.log)"
  [ -n "$RP" ] && { kill -INT $RP; wait $RP; rm -rf $EP; }
  exit 1
fi

echo "===== 4단계: 레이저로 용접선 긋기 ====="
if [ -n "$SLOW" ] || ! pgrep -f depth_camera.launch >/dev/null; then
  bash ~/laser/cam_snap.sh >/dev/null 2>&1 && echo "[준비] 카메라 다시 켬"
  T "카메라 준비"
fi
if [ "$REC" = 1 ]; then
  if [ -z "$RP" ]; then   # 기존 방식으로 넘어온 경우: 지금 켬
    rm -f /tmp/rec_go; EP=~/laser/dataset/ep_$(date +%Y%m%d_%H%M%S)
    python3 -u ~/laser/rec_episode_wait.py $EP > /tmp/rec.log 2>&1 & RP=$!; sleep 3
  fi
  kill -0 $RP 2>/dev/null || { echo "[경고] 기록 프로그램이 멈춤:"; tail -3 /tmp/rec.log; }
  touch /tmp/rec_go
fi
T "레이저 긋기 시작"
python3 -u ~/laser/tag_line.py $LINE_ARGS 2>&1 | grep -vE "경로|Warning|setattr|return self" | tee /tmp/tag_line.log
T "레이저 긋기 끝"
if [ "$REC" = 1 ]; then
  kill -INT $RP; wait $RP; rm -f /tmp/rec_go; grep "^\[기록\]" /tmp/rec.log || tail -5 /tmp/rec.log
  cp /tmp/tag_line.log $EP/tag_line.log
  echo "[데이터] $EP  (성공 여부는 meta.json 의 success)"
fi
echo "[끝] 기록: $L/weld_full_walk.log, 시각 $TL, 온도 감시 /tmp/temp_guard.log"
echo "----- 이번 실행 시각 -----"; sed -n "/^$RUN\$/,\$p" $TL | grep "시각"
tail -2 /tmp/temp_guard.log
