#!/usr/bin/env python3
"""laser.py - 24번 그리퍼로 레이저 버튼 누르기/떼기

  python3 laser.py on [값]     누름 (기본 ON=33). 34 = 버튼에 닿기만 하는 자리. 더 작게 하면 부러질 수 있음 → 최소 30
  python3 laser.py off         뗌 (OFF=60)
  python3 laser.py test 34 33  각 값을 5초씩 누르고 마지막에 off
다른 코드에서:  from laser import Laser;  L = Laser(node);  L.on();  L.off()
"""
import sys, time, rclpy
from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition, GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState
SID, ON, OFF, MIN_SAFE = 24, 33, 60, 30

class Laser:
    def __init__(self, node):
        self.n = node
        self.pub = node.create_publisher(ServosPosition, "/ros_robot_controller/bus_servo/set_position", 1)
        self.cli = node.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
        t = time.time()
        while self.pub.get_subscription_count() == 0 and time.time() - t < 5: rclpy.spin_once(node, timeout_sec=0.05)
    def _go(self, p, d=0.4):
        p = max(MIN_SAFE, int(p))
        m = ServosPosition(); m.duration = d; m.position = [ServoPosition(id=SID, position=p)]; self.pub.publish(m)
    def on(self, p=ON): self._go(p)
    def off(self): self._go(OFF)
    def read(self):
        r = GetBusServoState.Request(); c = GetBusServoCmd(); c.id = SID; c.get_position = 1; c.get_temperature = 1; r.cmd.append(c)
        if not self.cli.wait_for_service(timeout_sec=2): return None, None
        f = self.cli.call_async(r); rclpy.spin_until_future_complete(self.n, f, timeout_sec=1.0); s = f.result()
        if s and s.state and len(s.state[0].position): return s.state[0].position[-1], (list(s.state[0].temperature) or [None])[-1]
        return None, None

if __name__ == "__main__":
    rclpy.init(); n = rclpy.create_node("laser"); L = Laser(n)
    cmd = sys.argv[1] if len(sys.argv) > 1 else "off"
    try:
        if cmd == "on":
            L.on(int(sys.argv[2]) if len(sys.argv) > 2 else ON); time.sleep(0.6); print("[on]", L.read())
        elif cmd == "test":
            for v in [int(x) for x in sys.argv[2:]] or [34, 33]:
                L.on(v); time.sleep(0.6); print(f"[test] {v} 누르는 중 (5초) -> 레이저 켜졌는지 보세요. 읽은 값", L.read(), flush=True); time.sleep(4.4)
            L.off(); time.sleep(0.6); print("[test] off", L.read())
        else:
            L.off(); time.sleep(0.6); print("[off]", L.read())
    finally:
        rclpy.shutdown()
