#!/bin/bash
# run_final.sh - 최종 실행 (로봇에서). 대시보드 켜기 -> 위치 보정 -> 모서리 재기(레이저 끔) -> 한 번에 긋기 -> 팔 접고 토크 풀기
#   bash ~/laser/run_final.sh          판 앞에서 시작 (권장). 로봇을 작은 태그 정면 약 30cm 앞에 놓을 것
#   bash ~/laser/run_final.sh walk     맵 처음부터 걷기 (아직 자주 실패함: 태그 놓침, 서보 보드 USB 끊김)
# 설정은 2026-12-19 판 앞에서 네 번 연속 성공한 그대로. 걷는 동안 앞을 비우고, 앉은 뒤에는 레이저가 켜지니 판을 보지 말 것
# 대시보드: http://<로봇 IP>:8765    기록: ~/run_logs/wf_rec_last.log    긋기 데이터: ~/laser/dataset (성공 표시는 set_success.py)
# Ctrl-C 나 ssh 가 끊겨도 로봇은 계속 움직임. 멈추려면 메인 전원을 끌 것
LAST=~/run_logs/wf_rec_last.log
case "$1" in
  "")   export SKIP_TRACK=1 ;;
  walk) export SKIP_TRACK= ;;
  *)    sed -n 2,7p "$0"; exit 1 ;;
esac
if pgrep -f "run_re[c].sh|run_full[3].sh|weld_f[ua][a-z]*.sh|deploy_saf[e].py|tag_lin[e].py" >/dev/null; then echo "[최종] 이미 돌고 있음: 시작 안 함"; exit 1; fi
export DASH=1 ZT=0.30 TOL_YAW=3
export LINE_ARGS="--scan 7 --scan_px 2 --sync19 --lead_cm 3 --pose19 --kick 4 --log"
OLD=$(readlink $LAST)
export OLD
# 끝난 뒤 팔 접기까지 한 덩어리로 따로 띄움 (ssh 가 끊겨도 끝까지 감)
setsid nohup bash -c '
  bash ~/run_logs/run_rec.sh
  N=$(readlink ~/run_logs/wf_rec_last.log); [ "$N" = "$OLD" ] && exit 1
  pkill -TERM -f "hold2[0].py"; for i in $(seq 1 30); do pgrep -f "hold2[0].py" >/dev/null || break; sleep 0.1; done
  source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
  timeout 30 python3 ~/laser/fold_arm.py >> $N 2>&1 || echo "[팔] 접기 실패: 메인 전원을 끌 것" >> $N
  grep -q "레이저 긋기 끝" $N && echo "[최종] 끝: 선을 그었음" >> $N || echo "[최종] 끝: 선을 못 그었음" >> $N
' > /tmp/run_final.out 2>&1 < /dev/null &
P=$!
for i in $(seq 1 50); do [ "$(readlink $LAST)" != "$OLD" ] && break; kill -0 $P 2>/dev/null || break; sleep 0.2; done
[ "$(readlink $LAST)" = "$OLD" ] && { echo "[최종] 시작 실패"; cat /tmp/run_final.out; exit 1; }
echo "[최종] 대시보드: http://$(hostname -I | awk '{print $1}'):8765"
tail --pid=$P -n +1 -f "$(readlink $LAST)" | grep --line-buffered -vE "WAIT|Warn|setattr|return self"
grep -q "선을 그었음" "$(readlink $LAST)"
