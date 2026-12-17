#!/usr/bin/env python3
"""rec_episode_wait.py - rec_episode.py 와 같은데 미리 켜 두고, --go_file 이 생긴 순간부터 기록 (weld_fast.sh 용).

미리 켜 두면 파이썬·cv2·rclpy 로딩(젯슨에서 수 초)과 sleep 2 가 긋기 직전에서 빠진다.
신호 전에는 영상만 받고 저장·서보 읽기 안 함 (버스 부담 없음). 데이터에는 신호 뒤 프레임만 들어감.

원래 설명 (rec_episode.py): 긋기 한 번을 VLA 데이터 에피소드로 기록 (Ctrl-C / SIGINT 로 끝).

--rate Hz 로: 최신 RGB(jpg) + 깊이(png, uint16 mm) + 팔 서보 실제 위치(state) + 마지막으로 보낸 명령(action).
명령은 /ros_robot_controller/bus_servo/set_position 을 같이 들어서 얻는다 (tag_line.py 를 안 건드림).
서보는 한 번의 서비스 요청으로 19·21·22·23 을 읽는다. 앞 요청이 아직이면 그 칸은 앞 값 + stale.

 ~/laser/dataset/ep_YYYYmmdd_HHMMSS/
   rgb/000000.jpg  depth/000000.png  steps.jsonl  meta.json (끝나고 weld_full.sh 가 tag_line 기록을 붙임)
"""
import argparse, json, os, signal, sys, time
import numpy as np
import cv2, rclpy, rclpy.executors
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from ros_robot_controller_msgs.msg import ServosPosition, GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState
sys.path.insert(0, os.path.expanduser("~/aruco_stop"))
from big_marker_lead import to_bgr

ARM, LASER_ID = (19, 21, 22, 23), 24
ap = argparse.ArgumentParser()
ap.add_argument("out")
ap.add_argument("--rate", type=float, default=10.0)
ap.add_argument("--go_file", default="/tmp/rec_go", help="이 파일이 생기면 기록 시작")
ap.add_argument("--task", default="draw a straight weld line along the seam below the tag")
a = ap.parse_args()
if os.path.exists(a.go_file):
    os.remove(a.go_file)   # 지난번 신호가 남아 있으면 바로 기록이 시작되므로 지움
os.makedirs(os.path.join(a.out, "rgb")); os.makedirs(os.path.join(a.out, "depth"))

rclpy.init(); n = rclpy.create_node("rec_episode")
rgb = depth = None; cmd = {}; state = {}; fut = None; k = 0; t0 = time.monotonic(); stale = 0


def on_rgb(m):
    global rgb
    try:
        rgb = to_bgr(m)
    except ValueError:
        pass


def on_depth(m):
    global depth
    if m.encoding in ("16UC1", "mono16"):
        depth = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width]


def on_cmd(m):
    for p in m.position:
        cmd[p.id] = p.position


q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=2)
n.create_subscription(Image, "/depth_cam/rgb/image_raw", on_rgb, q)
n.create_subscription(Image, "/depth_cam/depth/image_raw", on_depth, q)
n.create_subscription(ServosPosition, "/ros_robot_controller/bus_servo/set_position", on_cmd, 10)
cli = n.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
cli.wait_for_service(timeout_sec=5)
fut_t = 0.0
f = open(os.path.join(a.out, "steps.jsonl"), "w")


go = False


def tick():
    global fut, fut_t, k, stale, go, t0
    if not go:
        if not os.path.exists(a.go_file):
            return
        go = True; t0 = time.monotonic(); print("[기록] 시작", flush=True)
    fresh = fut is not None and fut.done()
    if fresh:
        r = fut.result()
        if r and r.success:
            for i, s in zip(ARM, r.state):     # 요청 순서대로 옴
                if len(s.position):
                    state[i] = s.position[-1]
    if fut is None or fut.done() or time.monotonic() - fut_t > 0.5:   # 답이 안 오면 다시 (한 번 놓치면 끝까지 비었음, 2026-12-14)
        fut_t = time.monotonic()
        req = GetBusServoState.Request(); req.cmd = [GetBusServoCmd(id=i, get_position=1) for i in ARM]
        fut = cli.call_async(req)
    if rgb is None:
        return
    name = "%06d" % k
    cv2.imwrite(os.path.join(a.out, "rgb", name + ".jpg"), rgb, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if depth is not None:
        cv2.imwrite(os.path.join(a.out, "depth", name + ".png"), depth)
    stale += not fresh
    f.write(json.dumps({"t": round(time.monotonic() - t0, 3), "frame": name,
                        "state": [state.get(i) for i in ARM], "action": [cmd.get(i) for i in ARM],
                        "laser": cmd.get(LASER_ID) == 33, "stale": not fresh}) + "\n")
    k += 1


n.create_timer(1.0 / a.rate, tick)
signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
try:
    rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):   # rclpy 가 SIGINT 를 먼저 잡으면 뒤의 것
    pass
f.close()
json.dump({"task": a.task, "rate_hz": a.rate, "joints": list(ARM), "state": "measured pulse (0-1000, 0.24°/step)",
           "action": "last commanded pulse", "frames": k, "stale_steps": stale, "success": None},
          open(os.path.join(a.out, "meta.json"), "w"), ensure_ascii=False, indent=1)
print(f"[기록] {k}장, 서보 못 읽은 칸 {stale} -> {a.out}", flush=True)
