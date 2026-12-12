#!/usr/bin/env python3
"""hold_legs.py - 다리 18개를 지금 위치 그대로 토크 걸어 고정 (앉은 채 미끄러지지 않게). 풀 때는 relax_legs.sh"""
import time, rclpy
from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition, GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState
rclpy.init(); n = rclpy.create_node("hold_legs")
pub = n.create_publisher(ServosPosition, "/ros_robot_controller/bus_servo/set_position", 1)
cli = n.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state"); cli.wait_for_service(5)
t = time.time()
while pub.get_subscription_count() == 0 and time.time() - t < 5: rclpy.spin_once(n, timeout_sec=0.05)
pos = []
for i in range(1, 19):
    r = GetBusServoState.Request(); c = GetBusServoCmd(); c.id = i; c.get_position = 1; r.cmd.append(c)
    f = cli.call_async(r); rclpy.spin_until_future_complete(n, f, timeout_sec=0.5); s = f.result()
    if s and s.success and s.state and len(s.state[0].position): pos.append((i, s.state[0].position[-1]))
m = ServosPosition(); m.duration = 0.3; m.position = [ServoPosition(id=i, position=int(p)) for i, p in pos]; pub.publish(m)
time.sleep(0.5); print(f"다리 {len(pos)}/18 지금 위치로 고정:", pos, flush=True); rclpy.shutdown()
