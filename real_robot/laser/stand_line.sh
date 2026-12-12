#!/bin/bash
# stand_line.sh - 일어서서 레이저 선 긋고 바로 앉힌 뒤 다리 토크를 푼다 (서 있는 시간 ~40초)
# 사용: bash ~/laser/stand_line.sh [laser_line.py 옵션...]   예: bash ~/laser/stand_line.sh --half 60 --secs 6
# DRY=1 이면 레이저 안 켜고 움직임만, DRY=2(기본)면 dry 한 번 후 레이저로 한 번
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
trap 'python3 ~/laser/sit_legs.py 3; bash ~/laser/relax_legs.sh >/dev/null 2>&1; timeout 20 python3 ~/unload.py --off --yes --force --ids 19 </dev/null >/dev/null 2>&1; (cd ~/rl3p && ./walk.sh setup >/dev/null 2>&1); echo "[끝] 앉히고 다리·19번 토크 풀림"' EXIT
cd ~/rl3p
timeout 40 python3 -u deploy_safe.py --mode stand --exp 3r --skip --max_idle_s 90 --temp_max 45 2>&1 | tail -3
[ "${PIPESTATUS[0]}" -eq 0 ] || { echo "[중단] 일어서기 실패"; exit 1; }
DRY=${DRY:-2}
if [ "$DRY" -ge 1 ]; then python3 -u ~/laser/laser_line.py --dry "$@" || exit 1; fi
if [ "$DRY" -eq 2 ] || [ "$DRY" -eq 0 ]; then python3 -u ~/laser/laser_line.py "$@"; fi
