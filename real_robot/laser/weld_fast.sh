#!/bin/bash
# weld_fast.sh - weld_full.sh 와 같은 흐름인데 '보행 끝 -> 레이저 긋기' 사이 대기를 줄인 판 (weld_full.sh 는 그대로 둠)
#   바뀐 점
#   - 다리 토크를 ROS 토픽으로 풂 (relax_legs_topic.py): 서보 노드·카메라·온도 감시를 안 끔
#     -> 카메라 다시 켜기(최대 40초), 온도 감시 재시작(sleep 5) 없어짐
#     서보 노드가 없으면 기존 relax_legs.sh 로 자동 진행. 다리 명령 프로그램이 안 끝나면 토크 안 풀고 중단
#   - 카메라는 꺼져 있을 때만 cam_snap.sh
#   - REC=1: 기록 프로그램을 토크 푸는 동안 미리 켜 두고, 긋기 직전에 /tmp/rec_go 로 시작 (sleep 2 없어짐)
#   - 단계마다 시각 기록 -> ~/run_logs/weld_fast_times.log (전환 시간 비교용)
# 사용 (로봇): bash ~/laser/weld_fast.sh     옵션은 weld_full.sh 와 같음 (H21, H22, ALIGN_ARGS, REC, LINE_ARGS, MIN_V, SKIP_TRACK)
#   + ZT(목표 거리, 기본 0.20) TOL_Z(기본 0.015) RAND=1(목표 거리 0.20~0.25 무작위, 데이터용)
#   데이터 수집: REC=1 RAND=1 bash ~/laser/weld_fast.sh
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
L=~/run_logs; mkdir -p $L
MIN_V=${MIN_V:-11.4}
S=$(date +%s%N); TL=$L/weld_fast_times.log
RUN="===== $(date '+%F %T') weld_fast ====="; echo "$RUN" >> $TL
T(){ awk -v ms=$(( ($(date +%s%N) - S) / 1000000 )) -v t="$(date +%T)" -v m="$*" 'BEGIN{printf "[시각] %s  +%6.1fs  %s\n", t, ms/1000, m}' | tee -a $TL; }

bat(){ timeout 5 ros2 topic echo --once /ros_robot_controller/battery 2>/dev/null | grep -oE "[0-9]+" | head -1; }
mv=$(bat)
if [ -z "$mv" ] || [ "$mv" -lt $(python3 -c "print(int($MIN_V*1000))") ]; then
  echo "[중단] 배터리 ${mv:-?} mV < ${MIN_V} V: 충전 후 다시"; exit 1
fi
echo "[준비] 배터리 $mv mV" | tee -a $TL

guard(){ pkill -f temp_guard.py; bash ~/laser/guard_on.sh >/dev/null; echo "[준비] 온도 감시 켬 (50°C 이상 바로 토크 풂)"; }

T "시작"
echo "===== 1~2단계: 걷기 + 위치 보정 ====="
guard
[ -n "$SKIP_TRACK" ] && : ${H21:=200} ${H22:=370}
# 목표 거리 [m], 거리 허용 오차 [m]. 기본 0.20 ±0.015 (2026-12-17 실물: 0.20 에서 정렬·긋기 성공, ±0.008 은 30초 안에 못 맞춤)
# RAND=1 (데이터 수집): 목표 거리를 0.20~0.25 에서 무작위로 -> 매번 같은 자리에서만 긋는 데이터가 되지 않게
if [ "$RAND" = 1 ] && [ -z "$ZT" ]; then ZT=$(python3 -c "import random; print(round(random.uniform(0.20, 0.25), 3))"); fi
ZT=${ZT:-0.20}; TOL_Z=${TOL_Z:-0.015}
# 각도 허용 4.5° (기본 3°): 20cm 에서는 가장 짧은 돌기(0.5s)가 5~6° 돌아서 ±3° 안에 못 들어가고 왔다갔다 함 (2026-12-17 15회 실패).
# 긋기는 태그를 다시 재서 선 방향을 맞추고(--level) 19번이 가운데를 맞추니 4.5° 남아도 됨
echo "[준비] 목표 거리 ${ZT} m (허용 ±${TOL_Z} m)" | tee -a $TL
MIN_ZT=0.20   # 안전 하한: 앞발·판 간격을 눈으로 확인하고 정함 (2026-12-17). 더 가까우면 태그가 화면을 넘고 앞발이 판에 닿을 수 있음
if python3 -c "import sys; sys.exit(0 if $ZT >= $MIN_ZT else 1)"; then :; else
  echo "[중단] 목표 거리 $ZT m < $MIN_ZT m (안전 하한)"; exit 1; fi
H21=${H21:-450} H22=${H22:-520} ALIGN_ARGS="${ALIGN_ARGS:---tol_z $TOL_Z --tol_yaw ${TOL_YAW:-4.5} --max_iter 15 --max_time 50 --pan19}" \
  bash ~/aruco_stop/run_full3.sh 0.30 -1 3r -1 0.5 $ZT 2>&1 | tee $L/weld_full_walk.log
RES=$(grep -E "^\[align\] (끝|.*19번)" $L/weld_full_walk.log | tail -1)
echo "[보정 결과] ${RES:-없음}"
T "보행·보정 끝 (앉음)"
OK=0; echo "$RES" | grep -qE "^\[align\] (끝: )?맞음" && OK=1

# 기록 프로그램 미리 켜기 (토크 푸는 동안 로딩)
if [ "$REC" = 1 ] && [ $OK = 1 ]; then
  rm -f /tmp/rec_go
  EP=~/laser/dataset/ep_$(date +%Y%m%d_%H%M%S)
  python3 -u ~/laser/rec_episode_wait.py $EP > /tmp/rec.log 2>&1 & RP=$!
fi

echo "===== 3단계: 다리 토크 풀기 ====="
python3 -u ~/laser/relax_legs_topic.py; RC=$?
if [ $RC = 4 ]; then
  echo "[중단] 다리 명령 프로그램이 안 끝나서 토크를 안 풂 -> 로봇 상태를 눈으로 확인할 것"
  [ -n "$RP" ] && kill -INT $RP; exit 1
elif [ $RC != 0 ]; then
  echo "[전환] 토픽 방식 실패 (코드 $RC) -> 기존 relax_legs.sh (서보 노드 재시작, 카메라 꺼짐)"
  [ -n "$RP" ] && { kill -INT $RP; wait $RP; rm -rf $EP; RP=; }
  pkill -f temp_guard.py; bash ~/laser/relax_legs.sh; guard
  SLOW=1
fi
T "다리 토크 풂"
if [ $OK != 1 ]; then
  echo "[중단] 보정이 안 끝남 -> 레이저 안 긋고 끝 (기록 $L/weld_full_walk.log)"
  [ -n "$RP" ] && { kill -INT $RP; wait $RP; rm -rf $EP; }
  exit 1
fi

echo "===== 4단계: 레이저로 용접선 긋기 ====="
if [ -n "$SLOW" ] || ! pgrep -f depth_camera.launch >/dev/null; then
  bash ~/laser/cam_snap.sh >/dev/null 2>&1 && echo "[준비] 카메라 다시 켬"
  T "카메라 준비"
fi
if [ "$REC" = 1 ]; then
  if [ -z "$RP" ]; then   # 기존 방식으로 넘어온 경우: 지금 켬
    rm -f /tmp/rec_go; EP=~/laser/dataset/ep_$(date +%Y%m%d_%H%M%S)
    python3 -u ~/laser/rec_episode_wait.py $EP > /tmp/rec.log 2>&1 & RP=$!; sleep 3
  fi
  kill -0 $RP 2>/dev/null || { echo "[경고] 기록 프로그램이 멈춤:"; tail -3 /tmp/rec.log; }
fi
# 팔 범위 점검 (가까이 붙을 때 기본으로 켬): 레이저 끈 채로 계산만 해서, 서보가 끝까지 가는 경로면 긋지 않음
# 서보가 기구 끝에 닿은 채로 힘을 주면 모터가 탐. 범위는 ARM_22_MIN / ARM_19_MIN / ARM_19_MAX 로 바꿈
# 22번 하한 86: 2026-12-17 0.20m 긋기 기록에서 22번이 명령 75~83 에도 실제 85 에서 안 움직임 (끝에 닿음). servo22_floor.py 로 다시 잴 것
SEAM=${SEAM:-0}   # 기본 0 (태그 기준 가정, 2026-12-17 사용자 선택). 1: 긋기 전에 카메라로 모서리(용접선)를 직접 찾아 그 위치로 긋기 (seam_find.py). 0: 태그에서 10.5cm 아래 가정
[ "$SEAM" = 1 ] && ARM_CHECK=1   # 모서리 찾기는 팔 점검(레이저 자세) 뒤에 함
if [ "${ARM_CHECK:-$(python3 -c "print(1 if $ZT < 0.30 else 0)")}" = 1 ]; then
  python3 -u ~/laser/tag_line.py --show $LINE_ARGS 2>&1 | grep -E "^\[(태그|용접선|경로|끝)\]|못 닿음|안 보임|°C" | tee /tmp/tag_show.log
  if ! python3 - "${ARM_22_MIN:-86}" "${ARM_19_MIN:-250}" "${ARM_19_MAX:-750}" "$LINE_ARGS " <<'PY'
import re, sys
lo22, lo19, hi19 = map(float, sys.argv[1:4])
t = open("/tmp/tag_show.log").read()
m = re.search(r"\[경로\] \(19,(\d+)\): (.*)", t)
if not m:
    print("[팔 점검] 경로 계산 실패 (못 닿음/태그 안 보임) -> 안 그음"); sys.exit(1)
pts = [tuple(map(float, x)) for x in re.findall(r"\(([\d.]+),([\d.]+)\)", m.group(2))]
p19 = [p for p, _ in pts]; pv = [v for _, v in pts]
# tag_line.py 는 경로를 늘 "(19,21)" 로 찍지만 둘째 값은 위아래 서보(기본 --vert 22)다
vj = "21" if re.search(r"--vert\s+21", sys.argv[4]) else "22"
print(f"[팔 점검] 19번 {min(p19):.0f}~{max(p19):.0f} (허용 {lo19:.0f}~{hi19:.0f}), {vj}번 {min(pv):.0f}~{max(pv):.0f} (22번 하한 {lo22:.0f})")
bad = min(p19) < lo19 or max(p19) > hi19 or (vj == "22" and min(pv) < lo22)
sys.exit(1 if bad else 0)
PY
  then
    echo "[중단] 팔이 범위 끝까지 가야 하는 거리 -> 레이저 안 긋고 끝 (더 멀리서 다시)"
    [ -n "$RP" ] && { kill -INT $RP; wait $RP; rm -rf $EP; }
    exit 1
  fi
  T "팔 범위 점검 끝"
  if [ "$SEAM" = 1 ]; then   # 팔이 레이저 자세에 있는 지금 모서리를 찾음
    rm -f /tmp/seam_find.json
    SOUT=$(python3 -u ~/laser/seam_find.py 2>&1 | grep -E "^\[용접선 찾기\]|^SEAM_CM="); SRC=$?
    SRC=$(python3 -c "import json;print(json.load(open('/tmp/seam_find.json'))['code'])" 2>/dev/null || echo 3)
    echo "$SOUT" | grep "용접선 찾기" | tee -a $TL
    if [ "$SRC" = 0 ]; then
      SC=$(echo "$SOUT" | grep -oE "SEAM_CM=[0-9.]+" | cut -d= -f2)
      # off_up 0.4 (12/13 눈으로 맞춘 값)는 태그 가정 위치를 보정하던 값이라, 모서리를 직접 찾았으면 0 (초록 선 그대로)
      LINE_ARGS="$LINE_ARGS --seam_cm $SC --off_up ${OFF_UP:-0}"; echo "[용접선] 찾은 모서리(초록 선)로 긋기: 태그 아래 ${SC}cm, 위로 ${OFF_UP:-0}cm"
    elif [ "$SRC" = 4 ]; then
      echo "[중단] 모서리 위치가 맞지 않음 -> 레이저 안 긋고 끝 (그림 /tmp/seam_find.jpg)"
      [ -n "$RP" ] && { kill -INT $RP; wait $RP; rm -rf $EP; }
      exit 1
    else
      echo "[용접선] 못 찾음 -> 태그 가정(10.5cm)으로 긋기"
    fi
    T "용접선 찾기 끝"
  fi
fi
[ "$REC" = 1 ] && touch /tmp/rec_go   # 기록 시작 (팔 점검 동안은 기록 안 함)
T "레이저 긋기 시작"
python3 -u ~/laser/tag_line.py $LINE_ARGS 2>&1 | grep -vE "경로|Warning|setattr|return self" | tee /tmp/tag_line.log
T "레이저 긋기 끝"
if [ "$REC" = 1 ]; then
  kill -INT $RP; wait $RP; rm -f /tmp/rec_go; grep "^\[기록\]" /tmp/rec.log || tail -5 /tmp/rec.log
  cp /tmp/tag_line.log $EP/tag_line.log
  [ "$SEAM" = 1 ] && cp /tmp/seam_find.json /tmp/seam_find.jpg $EP/ 2>/dev/null
  # 성공 여부: 사람이 눈으로 보고 바로 적음 (y 성공 / n 실패 / 엔터 = 모름). meta.json 에 목표 거리·정렬 결과도 같이
  read -r -p "[데이터] 선이 용접선에 맞았나? (y/n/엔터=모름): " OKL < /dev/tty
  python3 - "$EP/meta.json" "$OKL" "$ZT" "$RES" <<'PY'
import json, os, sys
p, ok, zt, res = sys.argv[1:5]
m = json.load(open(p))
m["success"] = {"y": True, "n": False}.get(ok.strip().lower())
m["z_target_m"] = float(zt); m["align"] = res
sf = os.path.join(os.path.dirname(p), "seam_find.json")
if os.path.exists(sf):
    m["seam"] = json.load(open(sf))   # 태그 가정 / 컬러 / 뎁스로 잰 용접선 위치
json.dump(m, open(p, "w"), ensure_ascii=False, indent=1)
print(f"[데이터] success={m['success']} 저장")
PY
  echo "[데이터] $EP  (지금까지 $(ls -d ~/laser/dataset/ep_* 2>/dev/null | wc -l)개)"
fi
echo "[끝] 기록: $L/weld_full_walk.log, 시각 $TL, 온도 감시 /tmp/temp_guard.log"
echo "----- 이번 실행 시각 -----"; sed -n "/^$RUN\$/,\$p" $TL | grep "시각"
tail -2 /tmp/temp_guard.log
