#!/usr/bin/env python3
"""arm_pose.py - collect_loop.sh 도우미. 팔 온도 읽기 / 무작위 시작 자세로 보내기.

  python3 arm_pose.py temp            # 19,21,22,23 중 최고 온도 출력 (못 읽으면 -1)
  python3 arm_pose.py random          # laser_pose.json 근처 무작위 자세로 1.5초에 걸쳐 이동, 보낸 값 출력

무작위 범위 (모터 보호): 19 ±60, 21 ±25, 22 는 위쪽으로만 +0~40 (아래쪽 끝에 가깝기 때문, 2026-12-17 경로 22번 최저 74), 23 고정.
레이저는 항상 끔.
"""
import json, random, sys, time
import laser_kin as K

io = K.IO("arm_pose", camera=False)
try:
    if sys.argv[1:] == ["temp"]:
        ts = [io.read(i)[1] for i in (K.PAN, K.J21, K.J22, K.J23)]
        ts = [t for t in ts if t is not None]
        print(max(ts) if ts else -1)
    elif sys.argv[1:] == ["random"]:
        pose = {int(k): int(v) for k, v in json.load(open(K.POSE_FILE)).items() if k.isdigit()}
        tgt = {K.PAN: pose[K.PAN] + random.randint(-60, 60),
               K.J21: pose[K.J21] + random.randint(-25, 25),
               K.J22: pose[K.J22] + random.randint(0, 40),
               K.J23: pose[K.J23]}
        io.laser(False)
        io.send(1.5, list(tgt.items())); io.spin(1.8)
        print(" ".join(f"{i}={p}" for i, p in tgt.items()))
    else:
        sys.exit(__doc__)
finally:
    io.close()
