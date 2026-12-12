#!/usr/bin/env python3
"""laser_line.py - 저장한 레이저 자세(laser_pose.json)에서 19번(좌우)만 돌려 레이저로 가로선을 긋는다.

먼저 arm_teleop.py 로 레이저가 용접선 가운데에 닿는 자세를 잡고 w 로 저장해 둔다.
사용 (로봇에서, bash + ROS 환경, ~/rl3p/walk.sh setup 후):
  python3 ~/laser/laser_line.py                    # 기본: 가운데 기준 ±60칸(±14°), 6초
  python3 ~/laser/laser_line.py --half 80 --secs 8
  python3 ~/laser/laser_line.py --dry              # 레이저 안 켜고 움직임만
  python3 ~/laser/laser_line.py --curve 0.002      # 선이 끝으로 갈수록 처지거나 뜨면: 21번 += curve * (19번 변화)^2

순서: 자세로 이동(2초) -> 왼쪽 끝으로 -> 레이저 켬 -> 오른쪽 끝까지 일정 속도 -> 레이저 끔 -> 가운데 자세로.
Ctrl+C 를 눌러도 레이저는 끄고 끝낸다.
"""
import argparse, json, os, sys, time
import rclpy
from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition, GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState

LASER_ID, LASER_ON, LASER_OFF = 24, 33, 60
PAN, SHOULDER = 19, 21
POSE_FILE = os.path.expanduser("~/laser/laser_pose.json")

ap = argparse.ArgumentParser()
ap.add_argument("--half", type=int, default=60, help="가운데에서 양쪽으로 몇 칸 (1칸 0.24도)")
ap.add_argument("--secs", type=float, default=6.0, help="한쪽 끝에서 다른 쪽 끝까지 시간")
ap.add_argument("--curve", type=float, default=0.0, help="21번 보정: += curve * d19^2 (부호로 위/아래)")
ap.add_argument("--dry", action="store_true", help="레이저 안 켬")
ap.add_argument("--pose", default=POSE_FILE)
a = ap.parse_args()

if not os.path.exists(a.pose):
    sys.exit(f"{a.pose} 없음: 먼저 arm_teleop.py 로 자세 잡고 w")
pose = {int(k): int(v) for k, v in json.load(open(a.pose)).items() if k.isdigit()}

rclpy.init(); n = rclpy.create_node("laser_line")
pub = n.create_publisher(ServosPosition, "/ros_robot_controller/bus_servo/set_position", 1)
cli = n.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
if not cli.wait_for_service(timeout_sec=5):
    sys.exit("서보 노드 없음: cd ~/rl3p && ./walk.sh setup")
t = time.time()
while pub.get_subscription_count() == 0 and time.time() - t < 5:
    rclpy.spin_once(n, timeout_sec=0.05)


def send(d, items):
    m = ServosPosition(); m.duration = d
    m.position = [ServoPosition(id=i, position=int(max(0, min(1000, p)))) for i, p in items]
    pub.publish(m)


def read(sid):
    r = GetBusServoState.Request(); c = GetBusServoCmd(); c.id = sid; c.get_position = 1; c.get_temperature = 1
    r.cmd.append(c); f = cli.call_async(r); rclpy.spin_until_future_complete(n, f, timeout_sec=1.0); s = f.result()
    if s and s.success and s.state and len(s.state[0].position):
        return s.state[0].position[-1], (list(s.state[0].temperature) or [None])[-1]
    return None, None


def at(d19):
    """19번이 가운데에서 d19 칸일 때 목표 (19번, 21번)."""
    return [(PAN, pose[PAN] + d19), (SHOULDER, pose[SHOULDER] + a.curve * d19 * d19)]


for sid in pose:
    p, tc = read(sid)
    if tc is not None and tc >= 50:
        sys.exit(f"{sid}번 {tc}°C: 식힌 뒤 다시")
try:
    print(f"[자세] {pose} 로 이동 (2초)", flush=True)
    send(2.0, list(pose.items())); time.sleep(2.2)
    send(1.0, at(-a.half)); time.sleep(1.2)
    if not a.dry:
        send(0.4, [(LASER_ID, LASER_ON)]); time.sleep(0.6)
    print(f"[긋기] 19번 {pose[PAN] - a.half} -> {pose[PAN] + a.half}, {a.secs:.1f}초, 레이저 {'끔(dry)' if a.dry else 'ON'}", flush=True)
    steps = max(10, int(a.secs / 0.05)); dt = a.secs / steps
    t0 = time.monotonic()
    for k in range(steps + 1):
        d = -a.half + 2 * a.half * k / steps
        send(dt * 1.5, at(d))
        time.sleep(max(0.0, t0 + (k + 1) * dt - time.monotonic()))
finally:
    send(0.4, [(LASER_ID, LASER_OFF)]); time.sleep(0.5)
    send(1.0, list(pose.items())); time.sleep(1.1)
    print(f"[끝] 레이저 끔, 가운데 자세로. 19번 {read(PAN)[0]}", flush=True)
    rclpy.shutdown()
