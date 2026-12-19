#!/bin/bash
# weld_full.sh - 전체 통합: 계단 밑에서 걸어가 판 앞 0.30m 정지 -> 각도·좌우 보정 + 19번으로 태그 가운데
#                -> 앉고 다리 토크 풂 -> 레이저로 용접선 긋기 (tag_line.py) -> 19번 토크 풂
# 사용 (로봇): bash ~/laser/weld_full.sh            # 배터리 충분할 때 (11.4V 아래면 안 함)
#   H21/H22 = 카메라 시작 자세 (계단 밑에서 작은 태그 보이는 값 450/520), ALIGN_ARGS 로 보정 옵션 바꿈
#   REC=1 이면 긋기를 ~/laser/dataset/ep_* 로 기록 (rec_episode.py, VLA 데이터)
#   LINE_ARGS = tag_line.py 옵션 (예: LINE_ARGS="--dry" 이면 레이저 안 켜고 움직임만)
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
L=~/run_logs; mkdir -p $L
MIN_V=${MIN_V:-11.4}

bat(){ timeout 5 ros2 topic echo --once /ros_robot_controller/battery 2>/dev/null | grep -oE "[0-9]+" | head -1; }
mv=$(bat)
if [ -z "$mv" ] || [ "$mv" -lt $(python3 -c "print(int($MIN_V*1000))") ]; then
  echo "[중단] 배터리 ${mv:-?} mV < ${MIN_V} V: 충전 후 다시"; exit 1
fi
echo "[준비] 배터리 $mv mV"

# 대시보드: DASH=1 일 때만 켬 (로봇을 다른 조도 쓰므로 기본은 안 켬. 노트북의 rospider_demo.sh 가 DASH=1 로 실행)
if [ "${DASH:-0}" = 1 ] && [ -f ~/dashboard/dashboard.py ] && ! pgrep -f "dashboard/dashboard.py" >/dev/null; then
  setsid python3 ~/dashboard/dashboard.py > ~/run_logs/dashboard.log 2>&1 < /dev/null &
  echo "[준비] 대시보드 켬: http://$(hostname -I | awk '{print $1}'):8765"
fi

guard(){ pkill -f temp_guard.py; bash ~/laser/guard_on.sh >/dev/null; echo "[준비] 온도 감시 켬 (50°C 이상 바로 토크 풂)"; }

echo "===== 1~2단계: 걷기 + 위치 보정 (19번 가운데 맞춤 포함) ====="
# 온도 감시는 0.5초에 서보 하나씩만 읽는다. 3초마다 24개를 한꺼번에 읽었을 때는 보행 코드가
# '서보 응답 불량 ID 13 25%' 로 멈췄음. 하나씩이면 dry 루프 61->62ms, 응답 누락 0 (2026-12-13)
guard
# 판 앞에서 시작(SKIP_TRACK)이면 가까이 보는 자세에서: 450/520 이면 큰 태그만 따라가 작은 태그를 못 봄 (2026-12-14)
[ -n "$SKIP_TRACK" ] && : ${H21:=200} ${H22:=370}
H21=${H21:-450} H22=${H22:-520} ALIGN_ARGS="${ALIGN_ARGS:---tol_z 0.05 --max_iter 12 --pan19}" \
  bash ~/aruco_stop/run_full3.sh 0.30 -1 3r -1 0.5 0.30 2>&1 | tee $L/weld_full_walk.log
RES=$(grep -E "^\[align\] (끝|.*19번)" $L/weld_full_walk.log | tail -1)
echo "[보정 결과] ${RES:-없음}"

echo "===== 3단계: 다리 토크 풀기 ====="
pkill -f temp_guard.py
bash ~/laser/relax_legs.sh                     # 걷기·추적 끄고 다리 토크 풂, 서보 노드 다시 켬 (카메라 꺼짐)
guard
if ! echo "$RES" | grep -qE "^\[align\] (끝: )?맞음"; then   # 보정이 맞아야만 (19번만 맞은 건 안 됨)
  echo "[중단] 보정이 안 끝남 -> 레이저 안 긋고 끝 (기록 $L/weld_full_walk.log)"; exit 1
fi

echo "===== 4단계: 레이저로 용접선 긋기 ====="
bash ~/laser/cam_snap.sh >/dev/null 2>&1 && echo "[준비] 카메라 OK"
if [ "$REC" = 1 ]; then    # VLA 데이터: 긋기 동안 영상·서보 기록 -> ~/laser/dataset/ep_*
  EP=~/laser/dataset/ep_$(date +%Y%m%d_%H%M%S)
  python3 -u ~/laser/rec_episode.py $EP > /tmp/rec.log 2>&1 & RP=$!; sleep 2
fi
python3 -u ~/laser/tag_line.py $LINE_ARGS 2>&1 | grep -vE "경로|Warning|setattr|return self" | tee /tmp/tag_line.log
if [ "$REC" = 1 ]; then
  kill -INT $RP; wait $RP; grep "^\[기록\]" /tmp/rec.log || tail -5 /tmp/rec.log
  cp /tmp/tag_line.log $EP/tag_line.log
  echo "[데이터] $EP  (성공 여부는 meta.json 의 success)"
fi
echo "[끝] 기록: $L/weld_full_walk.log, 온도 감시 /tmp/temp_guard.log"
tail -2 /tmp/temp_guard.log
