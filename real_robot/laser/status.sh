#!/bin/bash
# 실행 중인 run_full3 로그 보기 (명령줄에 프로세스 이름이 안 들어가게 파일로 둠)
L=~/run_logs
echo "--- full3"; tail -${1:-12} $L/full3.out
echo "--- walk"; tail -6 $L/walk.log
echo "--- track"; tail -6 $L/track.log 2>/dev/null
echo "--- cam"; tail -3 $L/cam_track.log
