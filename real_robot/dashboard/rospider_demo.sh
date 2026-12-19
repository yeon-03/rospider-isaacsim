#!/bin/bash
# rospider_demo.sh - 노트북에서 실행: 로봇 전체 테스트(weld_full.sh)를 돌리고, 대시보드가 뜨면 브라우저를 자동으로 연다.
# 처음 한 번: bash rospider_demo.sh install   # 대시보드·스크립트를 로봇에 올림
# 사용: bash rospider_demo.sh                 # 기본 로봇 10.30.13.147
#       ROBOT_IP=192.168.149.1 bash rospider_demo.sh
#       CMD="bash ~/aruco_stop/run_full3.sh 0.47 -1 3p" bash rospider_demo.sh   # 다른 명령
# 노트북은 로봇과 같은 와이파이에만 있으면 됨 (ROS 설치 필요 없음, 브라우저만).
# 대시보드는 이 스크립트로 돌릴 때만 켜지고, 끝나면 엔터 한 번으로 끈다 (로봇 공용).
ROBOT_IP=${ROBOT_IP:-10.30.13.147}; ROBOT_USER=${ROBOT_USER:-ubuntu}
CMD="DASH=1 ${CMD:-bash ~/laser/weld_full.sh}"
URL="http://$ROBOT_IP:8765"
if [ "$1" = install ]; then   # 처음 한 번: 레포 파일을 로봇에 올림
  D=$(cd "$(dirname "$0")" && pwd); R=$D/..
  ssh "$ROBOT_USER@$ROBOT_IP" "mkdir -p ~/dashboard ~/laser ~/aruco_stop" &&
  scp "$D/dashboard.py" "$D/index.html" "$ROBOT_USER@$ROBOT_IP:~/dashboard/" &&
  scp "$R/laser/temp_guard.py" "$R/laser/weld_full.sh" "$ROBOT_USER@$ROBOT_IP:~/laser/" &&
  scp "$R/aruco_stop/run_full3.sh" "$ROBOT_USER@$ROBOT_IP:~/aruco_stop/" && echo "[설치] 로봇에 올림 끝"
  exit
fi
open_url(){ for i in $(seq 1 60); do curl -s -m 1 "$URL/state" >/dev/null && { xdg-open "$URL" >/dev/null 2>&1 || open "$URL" 2>/dev/null || echo "브라우저에서 열기: $URL"; return; }; sleep 1; done; echo "[대시보드] 60초 안에 안 뜸 ($URL)"; }
open_url &
ssh -t "$ROBOT_USER@$ROBOT_IP" "$CMD"
read -p "[대시보드] 엔터를 누르면 로봇의 대시보드를 끕니다 (다른 조가 쓰기 전에 꼭 끄기) " _
ssh "$ROBOT_USER@$ROBOT_IP" 'pkill -f dashboard/dashboard.py && echo "[대시보드] 끔" || echo "[대시보드] 이미 꺼져 있음"'
