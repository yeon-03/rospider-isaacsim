"""cam_home2.py - 카메라 시작 각도: 21번을 정한 위치로, 22번은 정한 위치(없으면 지금 자리)에 토크 고정.

사용: python3 cam_home2.py 21번위치 [22번위치]
  예) python3 cam_home2.py 92          # 21번 92, 22번은 지금 자리에 고정
      python3 cam_home2.py 92 480      # 21번 92, 22번 480
cam_home.py 와 같은 토픽(/ros_robot_controller/bus_servo/set_position)을 쓴다.
"""
import sys, time, rclpy
from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition, GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState

p21 = int(sys.argv[1]) if len(sys.argv) > 1 else 340
p22 = int(sys.argv[2]) if len(sys.argv) > 2 else None
rclpy.init(); n = rclpy.create_node('cam_home2')
pub = n.create_publisher(ServosPosition, '/ros_robot_controller/bus_servo/set_position', 1)
t = time.time()
while pub.get_subscription_count() == 0 and time.time() - t < 5: rclpy.spin_once(n, timeout_sec=0.05)

if p22 is None:   # 22번 지금 위치를 읽어 그 자리에 고정
    cli = n.create_client(GetBusServoState, '/ros_robot_controller/bus_servo/get_state')
    if cli.wait_for_service(timeout_sec=5.0):
        req = GetBusServoState.Request(); c = GetBusServoCmd(); c.id = 22; c.get_position = 1; req.cmd.append(c)
        f = cli.call_async(req); rclpy.spin_until_future_complete(n, f, timeout_sec=1.0); r = f.result()
        if r and r.success and len(r.state) and len(r.state[0].position):
            p22 = int(r.state[0].position[-1])
    if p22 is None:
        print('[경고] 22번 위치를 못 읽음 -> 22번은 안 건드림')

m = ServosPosition(); m.duration = 1.5
for i, p in ((21, p21), (22, p22)):
    if p is not None:
        s = ServoPosition(); s.id = i; s.position = max(0, min(1000, p)); m.position.append(s)


def read21():
    c2 = n.create_client(GetBusServoState, '/ros_robot_controller/bus_servo/get_state')
    if not c2.wait_for_service(timeout_sec=3.0):
        return None
    q = GetBusServoState.Request(); c = GetBusServoCmd(); c.id = 21; c.get_position = 1; q.cmd.append(c)
    f = c2.call_async(q); rclpy.spin_until_future_complete(n, f, timeout_sec=1.0); r = f.result()
    return int(r.state[0].position[-1]) if r and r.success and len(r.state) and len(r.state[0].position) else None


# 한 번 보낸 명령이 서보에 안 닿아 팔이 접힌 채로 걷기를 시작한 적이 있음 (2026-12-21) -> 실제 위치를 보고 다시 보냄
now = None
for k in range(4):
    pub.publish(m); time.sleep(2.0)
    now = read21()
    if now is not None and abs(now - p21) <= 40:
        break
    print(f'[준비] 카메라 21번이 {now} (목표 {p21}) -> 다시 보냄', flush=True)
ok = now is not None and abs(now - p21) <= 40
print(f'[준비] 카메라 21번 {p21}, 22번 {p22 if p22 is not None else "그대로"} 로 이동/고정' + ('' if ok else f'  [경고] 21번이 {now} 에 있음'))
rclpy.shutdown()
