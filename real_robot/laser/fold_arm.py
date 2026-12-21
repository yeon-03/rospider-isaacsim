#!/usr/bin/env python3
"""fold_arm.py - 레이저 끄고 팔을 접은 뒤 팔 토크(19~23)를 푼다. 긋기가 끝나고 서보를 식힐 때. hold20.py 는 먼저 끌 것 (run_final.sh 가 함)"""
import os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import laser_kin as K

io = K.IO("fold_arm", camera=False)
io.send(0.4, [(24, 60)]); time.sleep(0.5)              # 레이저 끔
# 20번(어깨)이 처져 있으면 21·22번이 끝까지 안 접힘 (12/21: 20번 297 에서 21번 202) -> 어깨도 같이 제자리로
io.send(2.5, [(20, 481), (21, 169), (22, 96)]); time.sleep(2.7)   # 접힌 자리: 토크를 풀어도 안 떨어짐
pos = {i: io.read(i) for i in (21, 22)}
# 접힌 구역이면 됨: 21번은 접힌 자리에서 140~170 사이로 멈춤 (12/21 141 에서 멈춰 실패했음)
if all(pos[i] and pos[i][0] is not None and pos[i][0] <= lim for i, lim in ((21, 200), (22, 130))):
    for i in (20, 21, 22, 23, 19):
        io.unload(i); time.sleep(0.05)
    print("[팔] 접고 토크 풂", pos); rc = 0
else:
    print("[팔] 못 접음 (읽은 값", pos, ") 팔을 손으로 받치고 메인 전원을 끌 것"); rc = 1
io.close(); sys.exit(rc)
