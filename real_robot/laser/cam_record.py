#!/usr/bin/env python3
"""cam_record.py - 발표 영상용: 로봇 카메라(컬러 + 뎁스)를 계속 저장. 서보는 안 읽음 (보행에 영향 없음).

  python3 ~/laser/cam_record.py ~/film/run1 &        # 켜 두고
  bash ~/laser/weld_fast.sh ...                       # 평소대로 실행
  kill -INT %1                                        # 끝나면 멈춤
저장: rgb/000000.jpg, depth/000000.jpg (색칠, 0.15~1.5m 고정 범위, 검정 = 값 없음), times.txt (프레임별 시각)
--rate Hz (기본 6). 3분이면 약 80MB.
"""
import argparse, os, signal, time
import numpy as np, cv2, rclpy, rclpy.executors
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image

ap = argparse.ArgumentParser()
ap.add_argument("out")
ap.add_argument("--rate", type=float, default=6.0)
ap.add_argument("--dmin", type=float, default=150.0)
ap.add_argument("--dmax", type=float, default=1500.0)
a = ap.parse_args()
os.makedirs(os.path.join(a.out, "rgb"), exist_ok=True); os.makedirs(os.path.join(a.out, "depth"), exist_ok=True)

rclpy.init(); n = rclpy.create_node("cam_record")
last = {}


def on_rgb(m):
    a_ = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
    last["rgb"] = cv2.cvtColor(a_, cv2.COLOR_RGB2BGR) if m.encoding.lower().startswith("rgb") else a_.copy()


def on_depth(m):
    if m.encoding in ("16UC1", "mono16"):
        last["d"] = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width].copy()


q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=2)
n.create_subscription(Image, "/depth_cam/rgb/image_raw", on_rgb, q)
n.create_subscription(Image, "/depth_cam/depth/image_raw", on_depth, q)
tf = open(os.path.join(a.out, "times.txt"), "w"); k = [0]


def tick():
    if "rgb" not in last:
        return
    name = "%06d" % k[0]
    cv2.imwrite(os.path.join(a.out, "rgb", name + ".jpg"), last["rgb"], [cv2.IMWRITE_JPEG_QUALITY, 85])
    if "d" in last:
        d = last["d"].astype(np.float32)
        c = np.clip((d - a.dmin) / (a.dmax - a.dmin) * 255, 0, 255).astype(np.uint8)
        c = cv2.applyColorMap(255 - c, cv2.COLORMAP_JET); c[d == 0] = 0     # 가까울수록 빨강
        cv2.imwrite(os.path.join(a.out, "depth", name + ".jpg"), c, [cv2.IMWRITE_JPEG_QUALITY, 85])
    tf.write(f"{name} {time.time():.3f}\n"); tf.flush(); k[0] += 1


n.create_timer(1.0 / a.rate, tick)
signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
print(f"[녹화] {a.out} 에 {a.rate}Hz 저장 시작 (멈춤: Ctrl+C / kill -INT)", flush=True)
try:
    rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
tf.close(); print(f"[녹화] {k[0]}장 -> {a.out}", flush=True)
