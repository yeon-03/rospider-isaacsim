#!/usr/bin/env python3
"""servo_teleop.py - 버스 서보 하나를 키보드로 조금씩 움직이기 (레이저 그리퍼 확인용)

사용 (로봇에서, bash + ROS 환경):
  python3 servo_teleop.py 25          # 25번
  python3 servo_teleop.py --scan      # 0~40번 중 응답하는 서보 찾기 (안 움직임)

키:  a / d  -10 / +10 칸     A / D  -50 / +50 칸
     s      위치·온도 읽기    h      시작 위치로     q  끝 (시작 위치로 돌려 놓고 끝)
1칸 = 0.24도. 범위는 0~1000 으로 자름. 목표와 실제가 40칸 넘게 벌어지면 막힘 경고.
"""
import sys, termios, tty, time, rclpy
from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition, GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState

rclpy.init(); n = rclpy.create_node("servo_teleop")
pub = n.create_publisher(ServosPosition, "/ros_robot_controller/bus_servo/set_position", 1)
cli = n.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
if not cli.wait_for_service(timeout_sec=5):
    sys.exit("서보 노드 없음: cd ~/rl3p && ./walk.sh setup")

def read(sid):
    r = GetBusServoState.Request(); c = GetBusServoCmd(); c.id = sid; c.get_position = 1; c.get_temperature = 1
    r.cmd.append(c); f = cli.call_async(r); rclpy.spin_until_future_complete(n, f, timeout_sec=1.0); s = f.result()
    if s and s.success and s.state and len(s.state[0].position):
        return s.state[0].position[-1], (list(s.state[0].temperature) or [None])[-1]
    return None, None

if len(sys.argv) > 1 and sys.argv[1] == "--scan":
    print("응답하는 서보:", [(i, read(i)[0]) for i in range(41) if read(i)[0] is not None]); sys.exit()

sid = int(sys.argv[1]) if len(sys.argv) > 1 else 25
home, temp = read(sid)
if home is None:
    sys.exit(f"{sid}번 응답 없음. --scan 으로 번호 확인 (전원·케이블도)")
t = time.time()
while pub.get_subscription_count() == 0 and time.time() - t < 5:
    rclpy.spin_once(n, timeout_sec=0.05)

def move(p, d=0.3):
    m = ServosPosition(); m.duration = d; m.position = [ServoPosition(id=sid, position=int(p))]; pub.publish(m)

target = home
print(f"[{sid}번] 시작 위치 {home}, {temp}°C.  a/d ±10  A/D ±50  s 읽기  h 시작위치  q 끝", flush=True)
fd = sys.stdin.fileno(); old = termios.tcgetattr(fd)
try:
    tty.setcbreak(fd)
    while True:
        k = sys.stdin.read(1)
        step = {"a": -10, "d": 10, "A": -50, "D": 50}.get(k)
        if step:
            target = max(0, min(1000, target + step)); move(target); time.sleep(0.35)
        elif k == "h":
            target = home; move(target, 0.8); time.sleep(0.9)
        elif k == "q":
            break
        elif k != "s":
            continue
        now, temp = read(sid)
        warn = "  ⚠ 막힘?" if now is not None and abs(now - target) > 40 else ""
        print(f"  목표 {target:4d}  실제 {now}  {temp}°C{warn}", flush=True)
finally:
    termios.tcsetattr(fd, termios.TCSADRAIN, old)
    move(home, 1.0); time.sleep(1.2)
    print(f"[끝] 시작 위치 {home} 로 돌림. 지금 {read(sid)[0]}", flush=True)
    rclpy.shutdown()
