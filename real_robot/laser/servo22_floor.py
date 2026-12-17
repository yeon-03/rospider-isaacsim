#!/usr/bin/env python3
"""servo22_floor.py - 22번이 실제로 어디까지 내려가는지 잰다 (레이저 끔, 짧게).

지금 팔 자세(레이저 자세 권장: tag_line.py --show 뒤)에서 22번만 START 부터 --step 씩 내리며
매번 --hold 초 기다리고 실제 위치·온도를 읽는다. 명령을 따라가지 못하면(실제 - 명령 > --lag) 2번 연속이면
그 자리를 '하한'으로 보고 바로 START 로 되돌린다. 끝까지 대고 미는 시간을 최대 2*hold 초로 제한.
  python3 ~/laser/servo22_floor.py              # 100 -> 60, 2칸씩
"""
import argparse, time
import laser_kin as K

ap = argparse.ArgumentParser()
ap.add_argument("--start", type=int, default=100)
ap.add_argument("--stop", type=int, default=60)
ap.add_argument("--step", type=int, default=2)
ap.add_argument("--hold", type=float, default=0.6)
ap.add_argument("--lag", type=int, default=3)
a = ap.parse_args()

io = K.IO("servo22_floor", camera=False)
io.laser(False)
try:
    io.send(1.0, [(K.J22, a.start)]); time.sleep(1.3)
    p, t = io.read(K.J22)
    print(f"[22번] 시작 {a.start} -> 실제 {p}, {t}°C", flush=True)
    bad, floor = 0, None
    for c in range(a.start - a.step, a.stop - 1, -a.step):
        io.send(a.hold * 0.8, [(K.J22, c)]); time.sleep(a.hold)
        p, t = io.read(K.J22)
        lag = None if p is None else p - c
        print(f"  명령 {c:4d}  실제 {p}  (차이 {lag:+d})  {t}°C" if p is not None else f"  명령 {c:4d}  못 읽음", flush=True)
        if lag is not None and lag > a.lag:
            bad += 1
            if bad >= 2:
                floor = p; break
        else:
            bad = 0
        if t is not None and t >= 50:
            print("[중단] 22번 50°C"); break
    print(f"[결과] 22번 하한 약 {floor} (이 아래로 명령하면 끝에 대고 밂)" if floor else "[결과] 끝까지 따라감 (하한 못 찾음)", flush=True)
finally:
    io.send(1.0, [(K.J22, a.start)]); time.sleep(1.2)
    io.close()
