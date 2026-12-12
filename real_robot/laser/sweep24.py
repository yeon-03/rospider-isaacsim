#!/usr/bin/env python3
"""24번(그리퍼 추정) 을 조금씩 움직이며 레이저 켜지는 위치 찾기. 사용: python3 sweep24.py [id] [step] [max] [hold_s]"""
import sys, time, rclpy
from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition, GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState
SID = int(sys.argv[1]) if len(sys.argv) > 1 else 24
STEP = int(sys.argv[2]) if len(sys.argv) > 2 else 30
MAXP = int(sys.argv[3]) if len(sys.argv) > 3 else 330
HOLD = float(sys.argv[4]) if len(sys.argv) > 4 else 3.0
rclpy.init(); n = rclpy.create_node("sweep24")
pub = n.create_publisher(ServosPosition, "/ros_robot_controller/bus_servo/set_position", 1)
cli = n.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
cli.wait_for_service(timeout_sec=5)
t = time.time()
while pub.get_subscription_count() == 0 and time.time() - t < 5: rclpy.spin_once(n, timeout_sec=0.05)
def read():
    r = GetBusServoState.Request(); c = GetBusServoCmd(); c.id = SID; c.get_position = 1; c.get_temperature = 1; r.cmd.append(c)
    f = cli.call_async(r); rclpy.spin_until_future_complete(n, f, timeout_sec=1.0); s = f.result()
    if s and s.success and s.state and len(s.state[0].position): return s.state[0].position[-1], (s.state[0].temperature or [None])[-1]
    return None, None
def move(p, d=0.6):
    m = ServosPosition(); m.duration = d; m.position = [ServoPosition(id=SID, position=int(p))]; pub.publish(m)
home, temp = read()
if home is None: sys.exit(f"{SID}번 응답 없음")
print(f"[시작] {SID}번 위치 {home}, {temp}°C. {STEP}칸씩 {HOLD:.0f}초마다 -> 최대 {MAXP}. 레이저 켜지는 순간 번호를 봐 두세요", flush=True)
t0 = time.time()
try:
    p = home
    while p + STEP <= MAXP:
        p += STEP; move(p); time.sleep(HOLD)
        now, temp = read()
        print(f"  {time.time()-t0:5.1f}s  목표 {p:4d}  실제 {now}  {temp}°C", flush=True)
        if now is not None and abs(now - p) > 40:
            print("  ⚠ 목표까지 못 감 (막힘) -> 멈춤", flush=True); break
finally:
    move(home, 1.0); time.sleep(1.5)
    print(f"[끝] 원래 위치 {home} 로 돌림. 지금 {read()[0]}", flush=True)
    rclpy.shutdown()
