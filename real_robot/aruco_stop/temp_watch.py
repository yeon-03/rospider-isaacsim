#!/usr/bin/env python3
"""temp_watch.py - 보행 중에도 서보 온도·전압을 계속 보는 창.

unload.py --watch 는 /dev/rrc 를 직접 열어서 보행 코드와 같이 못 쓴다.
이건 ros_robot_controller 서비스로 읽으므로 보행 중에 같이 켜 둘 수 있다.
먼저 ~/rl3p/walk.sh setup 이 돼 있어야 한다.

사용: python3 ~/aruco_stop/temp_watch.py [경고온도=50] [주기초=3]
"""
import sys, time, rclpy
from ros_robot_controller_msgs.srv import GetBusServoState
from ros_robot_controller_msgs.msg import GetBusServoCmd

WARN = float(sys.argv[1]) if len(sys.argv) > 1 else 50.0
PERIOD = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
IDS = list(range(1, 19)) + [19, 21, 22, 23]

rclpy.init(); n = rclpy.create_node('temp_watch')
cli = n.create_client(GetBusServoState, '/ros_robot_controller/bus_servo/get_state')
if not cli.wait_for_service(timeout_sec=5.0):
    print('서비스 없음: 먼저 cd ~/rl3p && ./walk.sh setup (보행 안 할 때는 unload.py --watch)')
    sys.exit(1)

def read(i):
    req = GetBusServoState.Request(); c = GetBusServoCmd(); c.id = i
    c.get_temperature = 1; c.get_voltage = 1; req.cmd.append(c)
    f = cli.call_async(req); rclpy.spin_until_future_complete(n, f, timeout_sec=0.5); r = f.result()
    if not (r and r.success and len(r.state)): return None, None
    s = r.state[0]
    t = s.temperature[-1] if len(s.temperature) else None
    v = s.voltage[-1] if len(s.voltage) else None
    if v is not None and v > 100: v = v / 1000.0   # mV -> V
    return t, v

print(f'[온도 감시] 경고 {WARN:.0f}°C, {PERIOD:.0f}초마다. 끝내려면 Ctrl+C')
try:
    while True:
        res = {i: read(i) for i in IDS}
        ts = {i: t for i, (t, v) in res.items() if t is not None}
        vs = [v for t, v in res.values() if v is not None]
        miss = [i for i, (t, v) in res.items() if t is None]
        hot = {i: t for i, t in ts.items() if t >= WARN}
        top = sorted(ts.items(), key=lambda x: -x[1])[:3]
        print(time.strftime('%H:%M:%S'),
              f'최고 {", ".join(f"{i}번 {t}°C" for i, t in top) if top else "-"}',
              f'| 전압 {min(vs):.2f}V' if vs else '| 전압 -',
              f'| 응답없음 {miss}' if miss else '', flush=True)
        if vs and min(vs) < 11.0: print('  ⚠ 전압 11.0 V 아래: 충전 필요')
        if hot: print(f'  ⚠ {WARN:.0f}도 이상 {hot}: 내려놓고 토크 풀고 식히기')
        time.sleep(PERIOD)
except KeyboardInterrupt:
    pass
rclpy.shutdown()
