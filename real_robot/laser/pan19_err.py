"""pan19_err.py - 19번(카메라 좌우) 명령 위치와 실제 위치 차이 재기.

목표마다 왼쪽(-40칸)과 오른쪽(+40칸)에서 각각 들어가 3초 동안 0.3초 간격으로 읽는다.
  차이가 늘 같은 쪽   -> 케이블/기울기처럼 한쪽에서 미는 힘
  도착 방향 따라 바뀜 -> 기어 유격(백래시)
  흔들림              -> 센서/제어 흔들림
50°C 이상이면 바로 토크 풀고 끝. 끝나면 19번 토크 풂.
사용: python3 pan19_err.py [--targets 450,500,550]
"""
import argparse, time, statistics as st
import laser_kin as K

ap = argparse.ArgumentParser()
ap.add_argument("--targets", default="450,500,550")
ap.add_argument("--approach", type=int, default=40)
ap.add_argument("--secs", type=float, default=3.0)
a = ap.parse_args()

io = K.IO("pan19_err", camera=False)
try:
    for tgt in [int(x) for x in a.targets.split(",")]:
        for side, off in (("왼쪽에서", -a.approach), ("오른쪽에서", +a.approach)):
            io.send(0.5, [(19, tgt + off)]); time.sleep(0.8)
            io.send(0.5, [(19, tgt)]); time.sleep(0.8)
            ps, t = [], None
            t0 = time.time()
            while time.time() - t0 < a.secs:
                r = io.read(19)
                if r:
                    ps.append(r[0]); t = r[1]
                    if t is not None and t >= 50:
                        io.unload(19); raise SystemExit(f"[중단] 19번 {t}°C -> 토크 풂")
                time.sleep(0.3)
            if ps:
                e = [p - tgt for p in ps]
                print(f"목표 {tgt} {side}: 차이 평균 {st.mean(e):+.1f}칸  범위 {min(e):+d}~{max(e):+d}  ({len(e)}번)  {t}°C", flush=True)
            else:
                print(f"목표 {tgt} {side}: 읽기 실패", flush=True)
finally:
    io.send(0.8, [(19, 500)]); time.sleep(1.0)
    io.unload(19); print("[끝] 19번 500 으로 돌리고 토크 풂", flush=True)
    io.close()
