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
ap.add_argument("--period", type=float, default=0.0, help="한 바퀴 다 읽은 뒤 쉬는 시간 [s]")
ap.add_argument("--gap", type=float, default=0.5,
                help="서보 하나 읽고 다음 서보까지 쉬는 시간 [s]. 한꺼번에 읽으면 걷기 코드가 응답을 놓쳐 멈춤 (2026-12-13)")
ap.add_argument("--quiet", action="store_true", help="한 바퀴마다 최고 온도 출력 안 함")
ap.add_argument("--no_pub", action="store_true", help="온도를 /rospider/servo_temps 로 내보내지 않음 (대시보드용, 서보를 더 읽지는 않음)")
a = ap.parse_args()
ids = [int(x) for x in a.ids.split(",") if x]

rclpy.init(); n = rclpy.create_node("temp_guard")
cli = n.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
pub = n.create_publisher(SetBusServoState, "/ros_robot_controller/bus_servo/set_state", 10)
from std_msgs.msg import String
import json
tpub = None if a.no_pub else n.create_publisher(String, "/rospider/servo_temps", 10)
last_t = {}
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


print(f"[guard] {len(ids)}개 서보, {a.limit:.0f}°C 이상이면 토크 풂 (하나씩 {a.gap}s 간격, 한 바퀴 약 {len(ids)*a.gap:.0f}s)", flush=True)
try:
    while rclpy.ok():
        temps = {}
        for i in ids:
            t = temp(i)
            if t is not None:
                temps[i] = t; last_t[i] = t
                if tpub is not None:
                    tpub.publish(String(data=json.dumps({"temps": last_t, "limit": a.limit})))
                if t >= a.limit:
                    unload(i)
                    print(f"[guard] {time.strftime('%H:%M:%S')} 토크 풂: {i}번 {t}°C", flush=True)
            time.sleep(a.gap)
        if temps and not a.quiet:
            top = sorted(temps.items(), key=lambda x: -x[1])[:3]
            print(f"[온도] {time.strftime('%H:%M:%S')} " + ", ".join(f"{i}번 {t}°C" for i, t in top)
                  + f" (읽음 {len(temps)}/{len(ids)})", flush=True)
        time.sleep(a.period)
except KeyboardInterrupt:
    pass
finally:
    rclpy.shutdown()
