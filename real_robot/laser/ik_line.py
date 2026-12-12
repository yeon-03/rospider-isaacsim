#!/usr/bin/env python3
"""ik_line.py - 레이저 점이 판 위에서 직선(로봇 좌우 방향)을 따라가도록 19/21번을 역기구학으로 계산해 보낸다.

팔 식은 weld_demo/rospider_arm.py (FINDINGS.md: Hiwonder FK와 일치 확인) 그대로:
  a1 = -0.24(p20-500), a2 = a1 - 0.24(p21-500), a3 = a2 - 0.24(p22-500)  (도, 수직에서 앞으로)
  yaw = +0.24(p19-500), 22번 축(손목점) = (L1 sin a1 + L2 sin a2, BASE_Z + L1 cos a1 + L2 cos a2)
레이저는 손목(22번 축)에서 마지막 링크 방향(a3)으로 나간다고 가정. 20번은 고정(--p20, 기본 500 = 수직).
22·23번은 laser_pose.json 값으로 고정하고, 점마다 yaw(19)와 21번만 푼다.

목표 직선: 가운데 자세(laser_pose.json)에서 레이저가 --dist m 앞에 닿는 점 P0를 잡고,
  P0 + (앞 --fwd, 위 --up) cm 를 지나는 좌우 직선을 ±--half_cm 만큼 따라간다.
  레이저 출발점이 거의 안 움직여서, --dist 가 틀려도 판 위 선은 직선으로 남고 길이·이동량만 달라진다.

사용 (로봇, ROS 환경):
  python3 ik_line.py --show                 # 계산만 (서보 안 움직임, ROS 없이도 됨)
  python3 ik_line.py --dry                  # 레이저 끄고 움직임만
  python3 ik_line.py --up -2 --secs 4       # 선을 2cm 아래로
"""
import argparse, json, math, os, sys, time

DEG = 0.24
BASE_Z, L1, L2 = 0.195, 0.08, 0.08
PAN, J21, J22, J23 = 19, 21, 22, 23
LASER_ID, LASER_ON, LASER_OFF = 24, 33, 60
POSE_FILE = os.path.expanduser("~/laser/laser_pose.json")

ap = argparse.ArgumentParser()
ap.add_argument("--pose", default=POSE_FILE)
ap.add_argument("--p20", type=float, default=500, help="20번(고정) 위치. 응답이 없어 수직(500)으로 가정")
ap.add_argument("--dist", type=float, default=0.25, help="손목에서 레이저 점까지 거리 [m] (대략)")
ap.add_argument("--fwd", type=float, default=0.0, help="목표선을 앞으로 [cm]")
ap.add_argument("--up", type=float, default=0.0, help="목표선을 위로 [cm]")
ap.add_argument("--half_cm", type=float, default=6.0, help="가운데에서 양쪽으로 [cm]")
ap.add_argument("--seg_cm", type=float, default=0.8, help="점 간격 [cm] (서보가 사이를 보간)")
ap.add_argument("--lead_cm", type=float, default=1.0, help="시작 전 같은 방향으로 미리 움직일 거리 (유격)")
ap.add_argument("--secs", type=float, default=4.0)
ap.add_argument("--show", action="store_true")
ap.add_argument("--dry", action="store_true")
a = ap.parse_args()

if os.path.exists(a.pose):
    pose = {int(k): int(v) for k, v in json.load(open(a.pose)).items() if k.isdigit()}
else:
    pose = {19: 495, 21: 420, 22: 83, 23: 502}
    print(f"{a.pose} 없음: 저장해 둔 값 {pose} 사용")

a1 = math.radians(-DEG * (a.p20 - 500))
c22 = math.radians(-DEG * (pose[J22] - 500))      # a3 - a2 (22번 고정)


def wrist(a2):
    return L1 * math.sin(a1) + L2 * math.sin(a2), BASE_Z + L1 * math.cos(a1) + L2 * math.cos(a2)


def a2_of(p21):
    return a1 + math.radians(-DEG * (p21 - 500))


def p21_of(a2):
    return 500 - math.degrees(a2 - a1) / DEG


def ray(p19, p21):
    """(출발점, 방향) 3D, 팔 좌표 (x 앞, y 왼쪽, z 위)."""
    yaw = math.radians(DEG * (p19 - 500)); a2 = a2_of(p21); a3 = a2 + c22
    r, z = wrist(a2)
    o = (r * math.cos(yaw), r * math.sin(yaw), z)
    d = (math.sin(a3) * math.cos(yaw), math.sin(a3) * math.sin(yaw), math.cos(a3))
    return o, d


def solve(t, a2_ref):
    """목표점 t를 레이저가 지나게 하는 (p19, p21). 19는 바로, 21은 이분법."""
    yaw = math.atan2(t[1], t[0]); rt = math.hypot(t[0], t[1]); zt = t[2]

    def f(a2):  # 손목점->목표 방향과 레이저 방향의 외적 (0이면 지남)
        r, z = wrist(a2); a3 = a2 + c22
        return math.sin(a3) * (zt - z) - math.cos(a3) * (rt - r)

    lo, hi = a2_ref - math.radians(40), a2_ref + math.radians(40)
    if f(lo) * f(hi) > 0:
        return None
    for _ in range(60):
        m = (lo + hi) / 2
        if f(lo) * f(m) <= 0: hi = m
        else: lo = m
    return 500 + math.degrees(yaw) / DEG, p21_of((lo + hi) / 2)


o0, d0 = ray(pose[PAN], pose[J21])
P0 = [o0[i] + a.dist * d0[i] for i in range(3)]
C = (P0[0] + a.fwd / 100, P0[1], P0[2] + a.up / 100)
half, seg, lead = a.half_cm / 100, a.seg_cm / 100, a.lead_cm / 100
n = max(2, math.ceil(2 * half / seg))
ys = [-half - lead] + [-half + 2 * half * k / n for k in range(n + 1)]   # 오른쪽(-y)에서 왼쪽(+y)으로
path, ref = [], a2_of(pose[J21])
for y in ys:
    s = solve((C[0], C[1] + y, C[2]), ref)
    if s is None:
        sys.exit(f"y={y*100:.1f}cm 에서 해 없음 (--dist/--up/--fwd 확인)")
    path.append((round(s[0]), round(s[1]))); ref = a2_of(s[1])

print(f"[목표] P0 x={P0[0]*100:.1f} y={P0[1]*100:.1f} z={P0[2]*100:.1f}cm (레이저 각 {math.degrees(a2_of(pose[J21])+c22):.0f}°, 180=아래)"
      f" -> 선 중심 x={C[0]*100:.1f} z={C[2]*100:.1f}cm, 길이 {2*a.half_cm:.0f}cm, 점 {len(path)}개")
print("[경로] (19, 21): " + " ".join(f"({p},{q})" for p, q in path))
mid = path[1 + n // 2]
print(f"[비교] 19 {path[1][0]}..{path[-1][0]}, 21 가운데 {mid[1]} / 양끝 {path[1][1]}, {path[-1][1]}")
if a.show:
    sys.exit(0)

import rclpy
from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition, GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState

rclpy.init(); node = rclpy.create_node("ik_line")
pub = node.create_publisher(ServosPosition, "/ros_robot_controller/bus_servo/set_position", 1)
cli = node.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
if not cli.wait_for_service(timeout_sec=5):
    sys.exit("서보 노드 없음: cd ~/rl3p && ./walk.sh setup")
t = time.time()
while pub.get_subscription_count() == 0 and time.time() - t < 5:
    rclpy.spin_once(node, timeout_sec=0.05)


def send(d, items):
    m = ServosPosition(); m.duration = float(d)
    m.position = [ServoPosition(id=i, position=int(max(0, min(1000, p)))) for i, p in items]
    pub.publish(m)


def temp(sid):
    r = GetBusServoState.Request(); r.cmd = [GetBusServoCmd(id=sid, get_temperature=1)]
    f = cli.call_async(r); rclpy.spin_until_future_complete(node, f, timeout_sec=1.0); s = f.result()
    return (list(s.state[0].temperature) or [None])[-1] if s and s.success and s.state else None


for sid in (PAN, J21, J22, J23):
    tc = temp(sid)
    if tc is not None and tc >= 50:
        sys.exit(f"{sid}번 {tc}°C: 식힌 뒤 다시")
try:
    send(2.0, list(pose.items())); time.sleep(2.2)
    send(1.2, [(PAN, path[0][0]), (J21, path[0][1])]); time.sleep(1.4)
    if not a.dry:
        send(0.4, [(LASER_ID, LASER_ON)]); time.sleep(0.6)
    print(f"[긋기] {a.secs:.1f}초, 레이저 {'끔(dry)' if a.dry else 'ON'}", flush=True)
    dt = a.secs / (len(path) - 1); t0 = time.monotonic()
    for k, (p19, p21) in enumerate(path[1:], 1):
        send(dt, [(PAN, p19), (J21, p21)])
        time.sleep(max(0.0, t0 + k * dt - time.monotonic()))
    time.sleep(0.2)
finally:
    send(0.4, [(LASER_ID, LASER_OFF)]); time.sleep(0.5)
    send(1.0, list(pose.items())); time.sleep(1.1)
    print("[끝] 레이저 끔, 가운데 자세로", flush=True)
    rclpy.shutdown()
