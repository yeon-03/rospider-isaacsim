"""hold19_test.py - 19번을 목표에 잡아 둘 때 온도 비교: 그냥(plain) vs 실제 위치로 명령 다시 맞춤(settle).

settle: 목표로 보낸 뒤 1초 기다려 실제 위치를 읽고 그 위치를 다시 명령 -> 목표와 차이 0 -> 계속 밀지 않음.
사용: python3 hold19_test.py plain|settle [--target 500 --secs 90]
50°C 이상이면 바로 토크 풂. 끝나면 토크 풂.
"""
import argparse, time
import laser_kin as K

ap = argparse.ArgumentParser()
ap.add_argument("mode", choices=["plain", "settle"])
ap.add_argument("--target", type=int, default=500)
ap.add_argument("--secs", type=float, default=90)
a = ap.parse_args()

io = K.IO("hold19", camera=False)
try:
    t0v = io.read(19)
    io.send(0.5, [(19, a.target + 40)]); time.sleep(0.8)
    io.send(0.5, [(19, a.target)]); time.sleep(1.0)
    cmd = a.target
    if a.mode == "settle":
        cmd = io.read(19)[0]; io.send(0.2, [(19, cmd)])
    print(f"[{a.mode}] 시작 {t0v[1]}°C, 명령 {cmd}", flush=True)
    t0 = time.time(); last = None
    while time.time() - t0 < a.secs:
        p, t = io.read(19) or (None, None)
        last = t
        if t is not None and t >= 50:
            print(f"[중단] {t}°C"); break
        if int(time.time() - t0) % 15 == 0:
            print(f"  {time.time() - t0:3.0f}s 위치 {p} (명령 {cmd})  {t}°C", flush=True)
        time.sleep(1.0)
    print(f"[{a.mode}] 끝 {last}°C (시작 {t0v[1]}°C)", flush=True)
finally:
    io.unload(19); io.close()
