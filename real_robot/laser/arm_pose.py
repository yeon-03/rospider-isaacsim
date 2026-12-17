#!/usr/bin/env python3
"""arm_pose.py - collect_loop.sh 도우미. 팔 온도 읽기 / 무작위 시작 자세로 보내기.

  python3 arm_pose.py temp            # 19,21,22,23 중 최고 온도 출력 (못 읽으면 -1)
  python3 arm_pose.py post            # 위치 보정이 끝난 직후 팔 자세(+실측 흔들림)로 1.5초에 걸쳐 이동, 보낸 값 출력

실제 순서는 항상 '위치 보정 -> 긋기' 라서, 긋기는 늘 보정 직후 자세에서 시작한다.
2026-12-17 실측 (SKIP_TRACK, 0.20~0.30 m): 보정 끝 21번 201~218, 22번 372~388, 19번 494~514.
그 범위 안에서만 흔든다 (그 밖의 자세는 실제로 나올 일이 없음).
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
    elif sys.argv[1:] == ["post"]:
        pose = {int(k): int(v) for k, v in json.load(open(K.POSE_FILE)).items() if k.isdigit()}
        tgt = {K.PAN: random.randint(494, 514),
               K.J21: random.randint(201, 218),
               K.J22: random.randint(372, 388),
               K.J23: pose[K.J23]}
        io.laser(False)
        io.send(1.5, list(tgt.items())); io.spin(1.8)
        print(" ".join(f"{i}={p}" for i, p in tgt.items()))
    else:
        sys.exit(__doc__)
finally:
    io.close()
