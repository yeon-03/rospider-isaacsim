#!/bin/bash
# draw_rec.sh - 앉은 자리에서 레이저 긋기만 하고 VLA 에피소드로 기록 (보정·걷기 없음)
#
# 먼저 run_rec.sh(또는 weld_fast.sh)로 판 앞에 붙고 앉아 있어야 함. 서보 노드·카메라·온도 감시·hold20 이 켜진 상태.
#   bash ~/run_logs/draw_rec.sh                                   # 기본 값으로
#   LINE_ARGS="--off_up 0.2 --level 0 --reverse" bash ~/run_logs/draw_rec.sh   # tag_line 옵션 바꿔서
#
# 순서
#   1) 19번(좌우) 온도가 COOL(40°C) 아래로 내려갈 때까지 기다림 (한 번 그을 때마다 19번이 약 6°C 오름)
#   2) rec_episode_wait.py 를 미리 켜고(로딩 수 초) /tmp/rec_go 로 기록 시작
#   3) tag_line.py $LINE_ARGS 로 긋기 -> 기록 끝 (SIGINT)
#   4) meta.json 에 line_args, z_target_m, note 를 적음. success 는 비워 둠 (눈으로 보고 나중에 채움)
#
# 기본 LINE_ARGS 는 2026-12-18 시험에서 가장 나았던 조합 (README_line_1218.md 참고)
#   --off_up 0.5   선 전체를 판 위쪽으로 0.5cm (0.2 는 눈으로 봤을 때 낮음)
#   --level 0      태그 가로 방향을 따라감 (--level 1 은 팔 기준 수평이라, 다리 토크 풀고 몸이 기울면 선도 기움)
#   --tilt_cm 0    --level 1 때 맞춘 기울기 보정(0.3)은 뺌
#   --seg_cm 0.4   명령 점 간격 (0.8 과 차이 거의 없음, 그대로 둠)
#   --end_off      끝 대기 전에 레이저 끔
#   --reverse      왼쪽 끝부터: 22번이 대부분 내려가는 쪽이라 걸렸다 튀는 게 없음
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
cd ~/laser
COOL=${COOL:-40}; ZT=${ZT:-0.25}
LINE_ARGS=${LINE_ARGS:---off_up 0.5 --level 0 --tilt_cm 0 --seg_cm 0.4 --end_off --reverse}
for i in $(seq 1 60); do
  t=$(grep -oE "19번 [0-9]+°C" /tmp/temp_guard.log | tail -1 | grep -oE "[0-9]+°" | tr -d °)
  [ -z "$t" ] || [ "$t" -lt $COOL ] && break
  echo "19번 ${t}°C 대기"; sleep 5
done
rm -f /tmp/rec_go
EP=~/laser/dataset/ep_$(date +%Y%m%d_%H%M%S)
python3 -u rec_episode_wait.py $EP > /tmp/rec.log 2>&1 & RP=$!
sleep 6                      # 젯슨에서 python·cv2·rclpy 로딩
touch /tmp/rec_go
python3 -u tag_line.py $LINE_ARGS 2>&1 | grep -vE "경로|Warning|setattr|return self" | tee /tmp/tag_line.log
kill -INT $RP; wait $RP; rm -f /tmp/rec_go
grep "^\[기록\]" /tmp/rec.log || tail -5 /tmp/rec.log
cp /tmp/tag_line.log $EP/tag_line.log
python3 - "$EP/meta.json" "$LINE_ARGS" "$ZT" <<'PY'
import json, sys
p, la, zt = sys.argv[1:4]
m = json.load(open(p)); m["success"] = None; m["z_target_m"] = float(zt); m["line_args"] = la
m["note"] = "앉은 자리에서 긋기만 (보정은 바로 앞 weld_fast 실행)"
json.dump(m, open(p, "w"), ensure_ascii=False, indent=1)
PY
echo "[데이터] $EP"
