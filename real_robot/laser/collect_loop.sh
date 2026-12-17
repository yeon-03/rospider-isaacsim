#!/bin/bash
# collect_loop.sh - 앉은 채로 '레이저 긋기'만 N번 반복하며 VLA 데이터를 쌓는다 (다리 안 씀)
#
# 먼저 weld_fast.sh 로 판 앞에 붙고 앉아 있는 상태에서 실행 (다리 토크 풀림, 서보 노드·카메라 켜짐).
#   bash ~/laser/collect_loop.sh 10         # 10회
# 한 회차:
#   1) 배터리·팔 온도 확인 (팔 최고 온도가 ARM_COOL 아래로 내려갈 때까지 기다림)
#   2) 팔을 '위치 보정 직후 자세'로 (arm_pose.py post, 실측 범위 안에서 조금씩 다르게): 실제 순서와 같은 시작 자세
#   3) 기록 시작 -> tag_line.py (태그 다시 재고 긋기) -> 기록 끝
#   4) meta.json: tag_line 이 끝까지 갔으면 success=true (자동 판정, 사람 확인은 나중에)
# 멈춤: Ctrl+C (레이저 끄고 기록 정리). 배터리 BAT_MIN 아래, 같은 실패 3번 연속이면 스스로 멈춤.
# 주 데이터는 매번 위치 보정까지 하는 weld_fast.sh (REC=1). 이건 보정 오차 한 점에서 반복 횟수를 늘리는 보조용.
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
N=${1:-10}
BAT_MIN=${BAT_MIN:-11.0}      # 다리를 안 쓰니 weld_fast(11.4)보다 낮게
ARM_COOL=${ARM_COOL:-42}      # 팔 서보 최고 온도가 이 아래일 때만 다음 회차 [°C]
LINE_ARGS=${LINE_ARGS:-}
L=~/run_logs; mkdir -p $L; LOG=$L/collect_loop.log
cd ~/laser

RP=""
cleanup(){
  echo; echo "[멈춤] 레이저 끔, 기록 정리"
  python3 -c "import laser_kin as K; io=K.IO('laser_off', camera=False); io.laser(False); io.close()" >/dev/null 2>&1
  [ -n "$RP" ] && { kill -INT $RP 2>/dev/null; wait $RP 2>/dev/null; }
  rm -f /tmp/rec_go
  echo "[끝] 데이터 $(ls -d ~/laser/dataset/ep_* 2>/dev/null | wc -l)개, 기록 $LOG"
  exit 0
}
trap cleanup INT TERM

# 준비 확인
timeout 5 ros2 service list 2>/dev/null | grep -q bus_servo/get_state || { echo "[중단] 서보 노드 없음 (cd ~/rl3p && ./walk.sh setup)"; exit 1; }
if pgrep -f "deploy_safe|deploy.py" >/dev/null; then echo "[중단] 걷기 코드가 돌고 있음 -> 앉고 끝난 뒤 실행"; exit 1; fi
pgrep -f depth_camera.launch >/dev/null || { bash ~/laser/cam_snap.sh >/dev/null 2>&1; echo "[준비] 카메라 켬"; }
pgrep -f temp_guard.py >/dev/null || { bash ~/laser/guard_on.sh >/dev/null; echo "[준비] 온도 감시 켬"; }
echo "===== $(date '+%F %T') collect_loop N=$N =====" | tee -a $LOG

bat(){ timeout 5 ros2 topic echo --once /ros_robot_controller/battery 2>/dev/null | grep -oE "[0-9]+" | head -1; }
fails=0
for i in $(seq 1 $N); do
  mv=$(bat)
  if [ -z "$mv" ] || [ "$mv" -lt $(python3 -c "print(int($BAT_MIN*1000))") ]; then
    echo "[멈춤] 배터리 ${mv:-?} mV < ${BAT_MIN} V" | tee -a $LOG; break
  fi
  for w in $(seq 1 60); do   # 최대 5분 식힘
    t=$(python3 arm_pose.py temp 2>/dev/null | tail -1)
    [ -n "$t" ] && [ "$t" -lt $ARM_COOL ] && break
    [ $w = 1 ] && echo "[식힘] 팔 최고 ${t}°C -> ${ARM_COOL}°C 아래까지 기다림"
    sleep 5
  done
  [ -n "$t" ] && [ "$t" -ge $ARM_COOL ] && { echo "[멈춤] 5분 기다려도 팔이 ${t}°C" | tee -a $LOG; break; }

  START=$(python3 arm_pose.py post | tail -1)
  rm -f /tmp/rec_go
  EP=~/laser/dataset/ep_$(date +%Y%m%d_%H%M%S)
  python3 -u rec_episode_wait.py $EP > /tmp/rec.log 2>&1 & RP=$!
  sleep 4   # 기록 프로그램 로딩 (젯슨에서 cv2·rclpy). 신호 전에는 저장 안 하니 넉넉히
  kill -0 $RP 2>/dev/null || { echo "[멈춤] 기록 프로그램이 안 켜짐:"; tail -3 /tmp/rec.log; RP=""; break; }
  touch /tmp/rec_go
  python3 -u tag_line.py $LINE_ARGS 2>&1 | grep -vE "경로|Warning|setattr|return self" > /tmp/tag_line.log
  kill -INT $RP; wait $RP; RP=""; rm -f /tmp/rec_go
  cp /tmp/tag_line.log $EP/tag_line.log 2>/dev/null
  OK=0; grep -q "^\[긋기" /tmp/tag_line.log && ! grep -qE "못 닿음|안 보임|°C: 식힌" /tmp/tag_line.log && OK=1
  python3 - "$EP/meta.json" "$OK" "$START" <<'PY'
import json, sys
p, ok, start = sys.argv[1:4]
try:
    m = json.load(open(p))
except Exception:
    sys.exit(0)
m["success"] = ok == "1"; m["success_source"] = "auto: tag_line 끝까지 감 (사람 확인 전)"
m["start_pose"] = start; m["mode"] = "collect_loop (앉은 채 긋기만)"
json.dump(m, open(p, "w"), ensure_ascii=False, indent=1)
PY
  frames=$(grep -oE "[0-9]+장" /tmp/rec.log | head -1)
  echo "[$i/$N] $(date +%T) $( [ $OK = 1 ] && echo 성공 || echo 실패 ) | 시작 $START | ${frames:-?} | $(basename $EP)" | tee -a $LOG
  if [ $OK = 1 ]; then fails=0; else
    fails=$((fails+1)); tail -2 /tmp/tag_line.log
    [ $fails -ge 3 ] && { echo "[멈춤] 3번 연속 실패" | tee -a $LOG; break; }
  fi
done
cleanup
