#!/usr/bin/env python3
"""arm_teleop.py - 팔 서보 여러 개를 키보드로 움직여 '레이저 자세' 를 잡고 저장한다.

사용 (로봇에서, bash + ROS 환경, 먼저 ~/rl3p/walk.sh setup):
  python3 ~/laser/arm_teleop.py

키:  1 2 3 4   움직일 서보 고르기 (19 좌우, 21 어깨, 22 팔꿈치, 23 손목)
     a / d     -10 / +10 칸      A / D  -50 / +50 칸   (1칸 = 0.24도)
     l         레이저 켜기/끄기 (24번 ON 33 / OFF 60)
     p         전체 위치 · 온도 읽기
     w         지금 자세를 ~/laser/laser_pose.json 에 저장
     q         끝: 레이저 끄고, 팔은 그 자리에 둠 (토크 걸린 채. 오래 두지 말 것)

움직인 서보만 토크가 걸린다. 시작 목표 = 지금 위치라 튀지 않는다.
온도가 WARN(50°C) 넘으면 그 서보는 더 안 움직인다.
"""
import json, os, sys, termios, time, tty
import rclpy
from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition, GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState

JOINTS = {"1": 19, "2": 21, "3": 22, "4": 23}
NAMES = {19: "좌우", 21: "어깨", 22: "팔꿈치", 23: "손목"}
LASER_ID, LASER_ON, LASER_OFF = 24, 33, 60
WARN = 50
POSE_FILE = os.path.expanduser("~/laser/laser_pose.json")

rclpy.init(); n = rclpy.create_node("arm_teleop")
pub = n.create_publisher(ServosPosition, "/ros_robot_controller/bus_servo/set_position", 1)
cli = n.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
if not cli.wait_for_service(timeout_sec=5):
    sys.exit("서보 노드 없음: cd ~/rl3p && ./walk.sh setup")
t = time.time()
while pub.get_subscription_count() == 0 and time.time() - t < 5:
    rclpy.spin_once(n, timeout_sec=0.05)


def read(sid):
    r = GetBusServoState.Request(); c = GetBusServoCmd(); c.id = sid; c.get_position = 1; c.get_temperature = 1
    r.cmd.append(c); f = cli.call_async(r); rclpy.spin_until_future_complete(n, f, timeout_sec=1.0); s = f.result()
    if s and s.success and s.state and len(s.state[0].position):
        return s.state[0].position[-1], (list(s.state[0].temperature) or [None])[-1]
    return None, None


def move(sid, p, d=0.3):
    m = ServosPosition(); m.duration = d; m.position = [ServoPosition(id=sid, position=int(p))]; pub.publish(m)


target = {}
for sid in list(JOINTS.values()) + [LASER_ID]:
    p, tc = read(sid)
    if p is None:
        sys.exit(f"{sid}번 응답 없음")
    target[sid] = p
cur = 21
laser = False


def show():
    parts = []
    for sid in JOINTS.values():
        p, tc = read(sid)
        parts.append(f"{sid}({NAMES[sid]}) {p} {tc}°C")
    print("  " + " | ".join(parts) + f" | 레이저 {'ON' if laser else 'off'}", flush=True)


print("[팔 텔레옵] 1~4 서보 고르기, a/d A/D 움직이기, l 레이저, p 읽기, w 저장, q 끝", flush=True)
show()
print(f"  지금 고른 서보: {cur}번 ({NAMES[cur]})", flush=True)
fd = sys.stdin.fileno(); old = termios.tcgetattr(fd)
try:
    tty.setcbreak(fd)
    while True:
        k = sys.stdin.read(1)
        if k in JOINTS:
            cur = JOINTS[k]; print(f"  -> {cur}번 ({NAMES[cur]}) 목표 {target[cur]}", flush=True)
        elif k in "aAdD" and k:
            step = {"a": -10, "d": 10, "A": -50, "D": 50}[k]
            p, tc = read(cur)
            if tc is not None and tc >= WARN:
                print(f"  ⚠ {cur}번 {tc}°C: 식힐 때까지 안 움직임", flush=True); continue
            target[cur] = max(0, min(1000, target[cur] + step)); move(cur, target[cur]); time.sleep(0.35)
            p, tc = read(cur)
            warn = "  ⚠ 막힘?" if p is not None and abs(p - target[cur]) > 40 else ""
            print(f"  {cur}번 목표 {target[cur]:4d}  실제 {p}  {tc}°C{warn}", flush=True)
        elif k == "l":
            laser = not laser; move(LASER_ID, LASER_ON if laser else LASER_OFF, 0.4)
            print(f"  레이저 {'ON' if laser else 'off'}", flush=True)
        elif k == "p":
            show()
        elif k == "w":
            pose = {str(sid): read(sid)[0] for sid in JOINTS.values()}
            pose["time"] = time.strftime("%Y-%m-%d %H:%M:%S")
            json.dump(pose, open(POSE_FILE, "w"), indent=1)
            print(f"  저장 {POSE_FILE}: {pose}", flush=True)
        elif k == "q":
            break
finally:
    termios.tcsetattr(fd, termios.TCSADRAIN, old)
    move(LASER_ID, LASER_OFF, 0.4); time.sleep(0.5)
    print("[끝] 레이저 끔. 팔은 그 자리 (토크 걸림). 쉴 때는 unload.py --off --yes --force --ids 19,21,22,23", flush=True)
    rclpy.shutdown()
