#!/bin/bash
# demo.sh - 노트북에서 한 번에: 로봇 실행(laser/run_final.sh) + 대시보드. 로봇과 같은 와이파이, ssh 키 필요
#   bash real_robot/demo.sh install   처음 한 번: 실행에 쓰는 파일을 로봇에 올림 (로봇에 있던 같은 이름 파일은 덮어씀)
#   bash real_robot/demo.sh           판 앞 약 30cm 에서 시작
#   bash real_robot/demo.sh walk      맵 처음부터 걷기 (아직 자주 실패함)
# 다른 로봇 주소: ROBOT_IP=192.168.149.1 bash real_robot/demo.sh
cd "$(dirname "$0")" || exit 1
export ROBOT_IP=${ROBOT_IP:-10.30.13.147} ROBOT_USER=${ROBOT_USER:-ubuntu}; T="$ROBOT_USER@$ROBOT_IP"
case "$1" in
  install)
    bash dashboard/rospider_demo.sh install || exit 1
    ssh "$T" 'mkdir -p ~/run_logs' && scp -q laser/*.py laser/*.sh laser/*.json "$T:laser/" &&
    scp -q aruco_stop/*.py aruco_stop/*.sh aruco_stop/*.json "$T:aruco_stop/" &&
    scp -q laser/run_rec.sh laser/draw_rec.sh laser/vla_one.sh "$T:run_logs/" && echo "[설치] 긋기 코드까지 올림 끝" ;;
  ""|walk) CMD="bash ~/laser/run_final.sh $1" bash dashboard/rospider_demo.sh ;;
  *) sed -n 2,6p demo.sh; exit 1 ;;
esac
