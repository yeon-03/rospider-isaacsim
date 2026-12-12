#!/usr/bin/env python3
"""temp_guard.py - 서보 온도를 계속 보다가 --limit(기본 50°C) 이상인 서보는 바로 토크를 푼다 (사용자 규칙, 2026-12-13).

사용 (로봇, ROS 환경, 서보 노드 켜진 상태). 다른 작업 동안 뒤에 켜 둔다:
  python3 ~/laser/temp_guard.py &            # 1~24번, 50°C
  python3 ~/laser/temp_guard.py --ids 19,21,22,23,24 --limit 48
주의: 21·22번을 풀면 팔이 떨어진다 (넘으면 그래도 푼다). 다리를 서 있는 채로 풀면 주저앉는다.
토크 풀기 = set_state enable_torque=1 (이 보드는 1 이 '푸는' 명령, weld_demo/FINDINGS.md).
"""
import argparse, time
import rclpy
from ros_robot_controller_msgs.msg import GetBusServoCmd, SetBusServoState, BusServoState
from ros_robot_controller_msgs.srv import GetBusServoState

ap = argparse.ArgumentParser()
ap.add_argument("--ids", default=",".join(str(i) for i in range(1, 25)))
ap.add_argument("--limit", type=float, default=50.0)
ap.add_argument("--period", type=float, default=3.0)
a = ap.parse_args()
ids = [int(x) for x in a.ids.split(",") if x]

rclpy.init(); n = rclpy.create_node("temp_guard")
cli = n.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
pub = n.create_publisher(SetBusServoState, "/ros_robot_controller/bus_servo/set_state", 10)
if not cli.wait_for_service(timeout_sec=5):
    raise SystemExit("서보 노드 없음")


def temp(i):
    r = GetBusServoState.Request(); r.cmd = [GetBusServoCmd(id=i, get_temperature=1)]
    f = cli.call_async(r); rclpy.spin_until_future_complete(n, f, timeout_sec=0.5); s = f.result()
    return (list(s.state[0].temperature) or [None])[-1] if s and s.success and s.state else None


def unload(i):
    for _ in range(2):
        m = SetBusServoState(); m.state = [BusServoState(present_id=[1, i], enable_torque=[1, 1])]
        pub.publish(m); time.sleep(0.05)


print(f"[guard] {len(ids)}개 서보, {a.limit:.0f}°C 이상이면 토크 풂", flush=True)
try:
    while rclpy.ok():
        hot = []
        for i in ids:
            t = temp(i)
            if t is not None and t >= a.limit:
                hot.append((i, t)); unload(i)
        if hot:
            print(f"[guard] {time.strftime('%H:%M:%S')} 토크 풂: " + ", ".join(f"{i}번 {t}°C" for i, t in hot), flush=True)
        time.sleep(a.period)
except KeyboardInterrupt:
    pass
finally:
    rclpy.shutdown()
