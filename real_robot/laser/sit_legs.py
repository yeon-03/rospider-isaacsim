#!/usr/bin/env python3
"""sit_legs.py - 다리 1~18을 앉은 자세로 천천히(기본 3초) 내린다. 끝나면 relax_legs.sh 로 토크를 풀 것."""
import sys, time
import rclpy
from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition

SIT = [(1, 739), (2, 301), (3, 261), (4, 712), (5, 504), (6, 496), (7, 757), (8, 289), (9, 218),
       (10, 749), (11, 497), (12, 498), (13, 756), (14, 237), (15, 173), (16, 821), (17, 497), (18, 500)]
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 3.0

rclpy.init(); n = rclpy.create_node("sit_legs")
pub = n.create_publisher(ServosPosition, "/ros_robot_controller/bus_servo/set_position", 1)
t = time.time()
while pub.get_subscription_count() == 0 and time.time() - t < 5:
    rclpy.spin_once(n, timeout_sec=0.05)
m = ServosPosition(); m.duration = secs
m.position = [ServoPosition(id=i, position=p) for i, p in SIT]
pub.publish(m); time.sleep(secs + 0.3)
print("[앉음]", flush=True)
rclpy.shutdown()
