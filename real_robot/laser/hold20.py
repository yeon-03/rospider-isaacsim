#!/usr/bin/env python3
"""hold20.py - 20번(어깨)을 계속 고정하되, 밀린 만큼 따라가서 서보가 버티며 뜨거워지는 걸 줄인다.

19번에서 확인한 것 (2026-12-13): 목표보다 몇 칸 모자라게 멈춘 채 계속 밀면 35초에 50°C.
실제 위치로 다시 명령하면 90초 동안 그대로. 20번도 걷는 동안 흔들려 몇 칸씩 밀리며 2.5분에 30→50°C (2026-12-18).

규칙 (--period 마다 위치·온도 읽기)
  - 목표에서 --band 칸 안에서 밀린 것: 그 자리를 새 명령으로 (안 싸움)
  - 받아들인 자리에서 --band 칸보다 처짐: 목표(--target)로 한 번 밀고, 다음 주기에도 못 갔으면 그 자리를 받아들임
    (목표 492 에 실제 485 로 7칸 모자란 채 계속 밀어 1분에 28→48°C, 2026-12-18)
  - 온도 --stop_c 이상: 더 명령 안 하고 끝 (온도 감시가 토크를 풀었는데 다시 걸면 안 됨)
읽기는 1초에 한 번 (버스를 자주 읽으면 걷기 루프가 서보 응답 불량으로 멈춤, 2026-12-13).

사용: python3 ~/laser/hold20.py            # 지금 위치를 목표로
      python3 ~/laser/hold20.py --target 492
끄기: pkill -f "hold2[0].py"   (꺼도 토크는 걸린 채로 남음)
"""
import argparse, signal, sys, time, rclpy
from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition, GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState

ap = argparse.ArgumentParser()
ap.add_argument("--id", type=int, default=20)
ap.add_argument("--target", type=int, default=None, help="기본: 시작할 때 읽은 위치")
ap.add_argument("--band", type=int, default=6, help="목표에서 이 칸 안이면 밀린 자리를 그대로 둠 (1칸 0.24°)")
ap.add_argument("--dead", type=int, default=2, help="명령과 실제가 이 칸 이상 다르면 실제 위치로 다시 명령")
ap.add_argument("--period", type=float, default=1.0)
ap.add_argument("--stop_c", type=float, default=48.0)
a = ap.parse_args()

rclpy.init(); n = rclpy.create_node("hold20")


def _term(*_):
    raise KeyboardInterrupt      # pkill(SIGTERM)로 안 꺼지던 것 (rclpy가 신호를 가로챔, 2026-12-18)


signal.signal(signal.SIGTERM, _term)
pub = n.create_publisher(ServosPosition, "/ros_robot_controller/bus_servo/set_position", 1)
cli = n.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
if not cli.wait_for_service(timeout_sec=10):
    sys.exit("서보 노드 없음: cd ~/rl3p && ./walk.sh setup")


def read():
    for _ in range(3):
        r = GetBusServoState.Request(); c = GetBusServoCmd(); c.id = a.id; c.get_position = 1; c.get_temperature = 1
        r.cmd.append(c); f = cli.call_async(r); rclpy.spin_until_future_complete(n, f, timeout_sec=0.5); s = f.result()
        if s and s.success and s.state and len(s.state[0].position):
            return s.state[0].position[-1], (list(s.state[0].temperature) or [None])[-1]
        time.sleep(0.1)
    return None, None


def move(v, d=0.3):
    m = ServosPosition(); m.duration = d; m.position = [ServoPosition(id=a.id, position=int(v))]; pub.publish(m)


p, t = read()
if p is None:
    sys.exit(f"{a.id}번 응답 없음")
T = a.target if a.target is not None else p
t0 = time.time()
while pub.get_subscription_count() == 0 and time.time() - t0 < 5:
    rclpy.spin_once(n, timeout_sec=0.05)
cmd = T; base = T; pushed = True; move(cmd, 0.8)
print(f"[hold20] {a.id}번 목표 {T} (지금 {p}, {t}°C), 허용 ±{a.band}칸, {a.stop_c:.0f}°C 이상이면 끝", flush=True)
last_print = 0
time.sleep(1.0)                          # 0.8s 이동이 끝난 뒤 첫 확인
try:
    while True:
        time.sleep(a.period)
        p, t = read()
        if p is None:
            continue
        if t is not None and t >= a.stop_c:
            move(p)                      # 실제 위치로 명령해서 버티기 멈춤
            print(f"[hold20] {t}°C >= {a.stop_c:.0f} -> 실제 {p}로 명령하고 끝 (토크 풀기는 온도 감시가)", flush=True)
            break
        if pushed:                       # 앞 주기에 목표로 밀었음
            pushed = False
            new = p if abs(p - T) >= a.dead else T   # 목표에 못 감 -> 실제 위치 받아들임 (계속 밀면 탐)
            base = new
        elif abs(p - base) > a.band:
            new = T; base = T; pushed = True         # 받아들인 자리에서 많이 처짐 -> 목표로 한 번 밀기
        elif abs(p - cmd) >= a.dead:
            new = p                      # 조금 밀림 -> 그 자리 (안 싸움)
        else:
            new = cmd
        if new != cmd:
            cmd = new; move(cmd)
        if time.time() - last_print > 30:
            last_print = time.time(); print(f"[hold20] {time.strftime('%T')} 실제 {p} 명령 {cmd} {t}°C", flush=True)
except KeyboardInterrupt:
    pass
rclpy.shutdown()
