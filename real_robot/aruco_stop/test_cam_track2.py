"""cam_track2.Tilt 자체 점검 (서보·ROS 없이): python3 test_cam_track2.py"""
from types import SimpleNamespace
from cam_track2 import Tilt

a = SimpleNamespace(small_id=1, big_id=2, y_small=0.5, y_big=0.2, deadband=0.04, gain=0.6, max_step=8,
                    split=0.5, small_stick_n=5, small_stick_s=2.0)
H, fy, cy = 400, 419, 190
tl = Tilt(a, [(21, 450, 1, 300), (22, 520, 1, 150)])

# 1. 한 번도 못 봤으면 훑는다
_, m = tl.update(0.0, {}, H, fy, cy); assert "찾는 중" in m, m
# 2. 큰 태그를 본 뒤 놓치면 훑지 않고 그대로
tl.update(1.0, {2: (320, 80)}, H, fy, cy)
before = tl.targets()
_, m = tl.update(5.0, {}, H, fy, cy); assert "그대로" in m and tl.targets() == before, m
# 3. 작은 태그 한 번(잘못 잡힘)으로는 큰 태그 따라가기를 안 막는다
tl.update(6.0, {1: (320, 200)}, H, fy, cy)
_, m = tl.update(6.1, {2: (320, 80)}, H, fy, cy); assert "큰" in m, m
# 4. 작은 태그를 5번 넘게 본 뒤 잠깐 안 보이면 큰 태그로 안 갈아탐
for k in range(5):
    tl.update(7.0 + k * 0.1, {1: (320, 200)}, H, fy, cy)
_, m = tl.update(7.6, {2: (320, 80)}, H, fy, cy); assert "작은" in m and "그대로" in m, m
print("ok")
