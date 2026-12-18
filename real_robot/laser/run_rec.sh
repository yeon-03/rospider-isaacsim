#!/bin/bash
# 판 앞 시작: 보정 -> 긋기, 데이터 기록(REC=1). 0.25m (0.20m은 22번 하한 86에 걸림, 2026-12-18)
# 서보 노드가 뜨면(카메라 OK) 20번 고정(hold20)과 화면 유지(cam_keep)를 켬. 배터리 읽기 실패면 3번까지 다시
LOG=~/run_logs/wf_rec_$(date +%m%d_%H%M).log; ln -sf $LOG ~/run_logs/wf_rec_last.log
for t in 1 2 3; do
  REC=1 SKIP_TRACK=1 TOL_Z=0.02 ZT=${ZT:-0.25} SEAM=0 LINE_ARGS="${LINE_ARGS---off_up 0.5}" \
    bash ~/laser/weld_fast.sh > $LOG 2>&1 < /dev/null &
  P=$!
  for i in $(seq 1 60); do grep -qE "카메라 OK|실패|중단" $LOG && break; sleep 2; done
  if grep -q "배터리 ?" $LOG; then wait $P; sleep 2; continue; fi
  if grep -q "카메라 OK" $LOG; then
    pgrep -f "hold2[0].py" >/dev/null || { setsid bash -c "source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10; exec python3 -u ~/laser/hold20.py --target ${T20:-492}" > /tmp/hold20.log 2>&1 < /dev/null & }
    setsid bash ~/laser/cam_keep.sh > /tmp/cam_keep.log 2>&1 < /dev/null &
  fi
  wait $P; break
done
echo "[run_rec] 끝" >> $LOG
