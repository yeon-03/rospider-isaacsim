"""servo_check.py - 서보 1~24번을 하나씩 N번 읽어 응답 빠짐·응답 시간·온도·전압을 본다. 서보는 안 움직임.
50°C 이상이면 그 서보 토크를 바로 풂.
사용: python3 servo_check.py [--n 20]
"""
import argparse, time, statistics as st
import rclpy
from ros_robot_controller_msgs.msg import GetBusServoCmd, SetBusServoState, BusServoState
from ros_robot_controller_msgs.srv import GetBusServoState

ap = argparse.ArgumentParser()
ap.add_argument("--n", type=int, default=20)
ap.add_argument("--ids", default=",".join(map(str, range(1, 25))))
a = ap.parse_args()

rclpy.init(); n = rclpy.create_node("servo_check")
cli = n.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
pub = n.create_publisher(SetBusServoState, "/ros_robot_controller/bus_servo/set_state", 10)
if not cli.wait_for_service(timeout_sec=5):
    raise SystemExit("서보 노드 없음")


def read(i):
    r = GetBusServoState.Request()
    r.cmd = [GetBusServoCmd(id=i, get_position=1, get_temperature=1, get_voltage=1)]
    t0 = time.monotonic(); f = cli.call_async(r)
    rclpy.spin_until_future_complete(n, f, timeout_sec=0.5); s = f.result()
    dt = (time.monotonic() - t0) * 1000
    if not (s and s.success and s.state and len(s.state[0].position)):
        return None, dt
    x = s.state[0]
    return ((list(x.position) or [None])[-1], (list(x.temperature) or [None])[-1], (list(x.voltage) or [None])[-1]), dt


bad = []
print(f"{'ID':>3} {'빠짐':>6} {'응답ms(평균/최대)':>16} {'위치':>5} {'온도':>5} {'전압V':>6}", flush=True)
for i in [int(x) for x in a.ids.split(",")]:
    ok, ms, last = 0, [], None
    for _ in range(a.n):
        v, dt = read(i); ms.append(dt)
        if v:
            ok += 1; last = v
            if v[1] is not None and v[1] >= 50:
                pub.publish(SetBusServoState(state=[BusServoState(present_id=[1, i], enable_torque=[1, 1])]))
                print(f"  {i}번 {v[1]}°C -> 토크 풂", flush=True)
        time.sleep(0.02)
    miss = 100 * (a.n - ok) / a.n
    p, t, vv = last or (None, None, None)
    flag = "  <-- 확인" if miss > 0 or (t or 0) >= 45 else ""
    if flag:
        bad.append(i)
    print(f"{i:>3} {miss:5.0f}% {st.mean(ms):7.1f}/{max(ms):6.1f}   {p!s:>5} {t!s:>5} {(vv / 1000 if vv else 0):6.2f}{flag}", flush=True)
print(f"[끝] 확인할 서보: {bad or '없음'}", flush=True)
rclpy.shutdown()
