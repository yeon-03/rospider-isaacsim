#!/bin/bash
# run_rec.sh - 판 앞에서 시작: 위치 보정 -> 다리 토크 풂 -> 레이저 긋기, 긋기를 VLA 에피소드로 기록 (REC=1)
#
# 로봇을 판 정면, 약 25~30cm 앞에 놓고 실행. 걷기 단계는 건너뜀 (SKIP_TRACK=1)
# 맵 처음 자리에서 걷기부터: SKIP_TRACK= bash ~/run_logs/run_rec.sh  (빈 값이면 weld_fast 가 걷기 단계를 함)
#   bash ~/run_logs/run_rec.sh
#   ZT=0.22 LINE_ARGS="--off_up 0.5" bash ~/run_logs/run_rec.sh     # 값 바꿔서
# 로그: ~/run_logs/wf_rec_MMDD_HHMM.log (최근 것은 wf_rec_last.log), 데이터: ~/laser/dataset/ep_*
#
# 값 (2026-12-18)
#   ZT=0.25     목표 거리. 0.20m 는 팔 점검에서 22번이 하한 86 아래(73~82)로 가야 해서 안 그음
#   TOL_Z=0.015 거리 허용 (weld_fast 기본). 0.02 도 긋기는 태그를 다시 재서 괜찮지만 데이터를 맞추려고 되돌림
#   SEAM=0      용접선 = 태그 중심에서 10.5cm 아래 가정 (모서리 찾기 안 함)
#   LINE_ARGS   tag_line 옵션. 기본은 시험에서 가장 나았던 조합 (README_line_1218.md)
#
# 이 스크립트가 따로 해 주는 것
#   - weld_fast 의 배터리 읽기가 실패("배터리 ?")하면 3번까지 다시 (젯슨 막 켰을 때 ROS 데몬이 늦음)
#   - 로그에 "카메라 OK" 가 뜬 뒤(=서보 노드 켜짐) hold20(20번 고정)과 cam_keep(화면 유지)을 켬
#     처음부터 같이 켜면 카메라를 둘이 동시에 켜다 부딪혀 "영상이 안 들어옴"
#     hold20 은 ROS 환경을 불러와야 해서 bash -c 로 source 후 실행 (안 하면 rclpy 없음으로 바로 꺼짐)
#   - weld_fast 의 성공 y/n 질문은 백그라운드라 못 받음 -> success=None 으로 저장, 나중에 채움
LOG=~/run_logs/wf_rec_$(date +%m%d_%H%M).log; ln -sf $LOG ~/run_logs/wf_rec_last.log
for t in 1 2 3; do
  REC=1 SKIP_TRACK=${SKIP_TRACK-1} TOL_Z=${TOL_Z:-0.015} ZT=${ZT:-0.25} SEAM=0 \
    LINE_ARGS="${LINE_ARGS---off_up 0.5 --level 0 --tilt_cm 0 --seg_cm 0.4 --end_off --reverse}" \
    bash ~/laser/weld_fast.sh > $LOG 2>&1 < /dev/null &
  P=$!
  for i in $(seq 1 60); do grep -qE "카메라 OK|실패|중단" $LOG && break; sleep 2; done
  if grep -q "배터리 ?" $LOG; then wait $P; sleep 2; continue; fi
  if grep -q "카메라 OK" $LOG; then
    pgrep -f "hold2[0].py" >/dev/null || { setsid bash -c "source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10; exec python3 -u ~/laser/hold20.py --target ${T20:-492}" > /tmp/hold20.log 2>&1 < /dev/null & }
    pgrep -f "cam_kee[p].sh" >/dev/null || setsid bash ~/laser/cam_keep.sh > /tmp/cam_keep.log 2>&1 < /dev/null &
    # 카메라를 다시 켜면 먼저 떠 있던 대시보드가 영상을 못 받을 때가 있음 -> 영상이 안 들어오면 대시보드만 다시 켬 (2026-12-19)
    if [ "${DASH:-0}" = 1 ]; then ( sleep 5; curl -s -m 3 localhost:8765/state | grep -q '"cam_ok": false' || exit 0
      pkill -f "dashboard/dashboar[d].py"; sleep 1; cd ~/dashboard || exit
      source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
      exec setsid python3 -u ~/dashboard/dashboard.py ) > ~/run_logs/dashboard.log 2>&1 < /dev/null &
    fi
  fi
  wait $P; break
done
echo "[run_rec] 끝" >> $LOG
