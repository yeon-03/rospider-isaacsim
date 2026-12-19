#!/bin/bash
# vla_one.sh - SmolVLA 데이터 한 회: 판 앞에서 보정 -> 긋기 (run_rec.sh), 에피소드를 5개씩 세트 폴더로 옮김
#
#   bash ~/run_logs/vla_one.sh            # 한 회
#   OUT=~/laser/vla_1219 PER=5 ...        # 세트 폴더 위치, 세트당 개수
# 결과: $OUT/set_1/ep_*, set_2/ep_* ... (회차 순서대로 5개씩). 로그 ~/run_logs/wf_rec_last.log
#
# 값 (2026-12-19, 사용자): 거리 0.30m (12/13~14 '제일 잘됨' 거리), 긋기 옵션은 tag_line 기본값 (LINE_ARGS 비움)
# 0.30m 이면 weld_fast 의 팔 범위 점검은 안 함 (ZT < 0.30 일 때만)
# 성공 여부는 백그라운드라 질문을 못 받아 null -> set_success.py y/n 로 채움. n 이면 vla_1219/fail/ 로 빠져서
# 세트에는 성공만 5개씩 쌓임 (개수는 set_*/ep_* 로 셈)
OUT=${OUT:-~/laser/vla_1219}; PER=${PER:-5}
eval OUT=$OUT
mkdir -p $OUT
before=$(ls -d ~/laser/dataset/ep_* 2>/dev/null | sort | tail -1)
ZT=${ZT:-0.30} LINE_ARGS="${LINE_ARGS-}" bash ~/run_logs/run_rec.sh
after=$(ls -d ~/laser/dataset/ep_* 2>/dev/null | sort | tail -1)
if [ -z "$after" ] || [ "$after" = "$before" ]; then
  echo "[vla] 새 에피소드 없음 (보정 실패 등) -> $(grep -E '중단|보정 결과' ~/run_logs/wf_rec_last.log | tail -2)"; exit 1
fi
n=$(ls -d $OUT/set_*/ep_* 2>/dev/null | wc -l)
set=$(( n / PER + 1 ))
mkdir -p $OUT/set_$set && mv "$after" $OUT/set_$set/
echo "[vla] $(basename $after) -> set_$set  (전체 $((n + 1))개)"
