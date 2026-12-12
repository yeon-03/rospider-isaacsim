#!/usr/bin/env python3
"""save_pose.py - 팔(19 21 22 23) 지금 위치를 읽어 ~/laser/laser_pose.json 에 저장 (손으로 자세 잡은 뒤).

  python3 ~/laser/save_pose.py          # 저장
  python3 ~/laser/save_pose.py --show   # 읽기만
"""
import json, os, sys, time
import rclpy
from ros_robot_controller_msgs.msg import GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState

IDS = (19, 21, 22, 23)
POSE_FILE = os.path.expanduser("~/laser/laser_pose.json")
rclpy.init(); n = rclpy.create_node("save_pose")
cli = n.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
if not cli.wait_for_service(timeout_sec=5):
    sys.exit("서보 노드 없음: cd ~/rl3p && ./walk.sh setup")


def read(sid):
    r = GetBusServoState.Request(); c = GetBusServoCmd(); c.id = sid; c.get_position = 1; c.get_temperature = 1
    r.cmd.append(c); f = cli.call_async(r); rclpy.spin_until_future_complete(n, f, timeout_sec=1.0); s = f.result()
    if s and s.success and s.state and len(s.state[0].position):
        return s.state[0].position[-1], (list(s.state[0].temperature) or [None])[-1]
    return None, None


pose = {}
for i in IDS:
    p, tc = read(i)
    print(f"{i}번 위치 {p}  {tc}°C", flush=True)
    pose[str(i)] = p
if "--show" not in sys.argv:
    if None in pose.values():
        sys.exit("읽기 실패한 서보가 있어서 저장 안 함")
    pose["time"] = time.strftime("%Y-%m-%d %H:%M:%S")
    json.dump(pose, open(POSE_FILE, "w"), indent=1)
    print(f"저장 {POSE_FILE}", flush=True)
rclpy.shutdown()
