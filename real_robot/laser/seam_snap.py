#!/usr/bin/env python3
"""seam_snap.py - 용접선(ㄴ자 모서리)을 표시 없이 볼 수 있는지 확인용 사진. 로봇·팔 안 움직임.

레이저 자세(tag_line.py --show 뒤 그 자세 그대로)에서 찍는다:
  python3 ~/laser/tag_line.py --show      # 레이저 자세로 가서 태그 재고 계산만
  python3 ~/laser/seam_snap.py            # 지금 자세에서 컬러·뎁스 한 장씩
저장: /tmp/seam_rgb.jpg (컬러), /tmp/seam_depth.jpg (뎁스 색칠, 검정 = 값 없음), /tmp/seam_depth.png (원본 mm)
출력: 뎁스 값이 있는 비율, 거리 범위 -> 반짝이는 판이면 값 없음이 많음
"""
import cv2, numpy as np, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image

rclpy.init(); n = rclpy.create_node("seam_snap"); got = {}
q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=2)
n.create_subscription(Image, "/depth_cam/rgb/image_raw", lambda m: got.setdefault("rgb", m), q)
n.create_subscription(Image, "/depth_cam/depth/image_raw", lambda m: got.setdefault("d", m), q)
for _ in range(100):
    if "rgb" in got and "d" in got:
        break
    rclpy.spin_once(n, timeout_sec=0.1)
if "rgb" not in got:
    raise SystemExit("컬러 영상 없음 (cam_snap.sh)")
m = got["rgb"]; a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
rgb = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding.lower().startswith("rgb") else a.copy()
cv2.imwrite("/tmp/seam_rgb.jpg", rgb)
print(f"[컬러] {m.width}x{m.height} -> /tmp/seam_rgb.jpg")
if "d" in got:
    m = got["d"]
    d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width]
    cv2.imwrite("/tmp/seam_depth.png", d)
    v = d[d > 0]
    print(f"[뎁스] {m.width}x{m.height}, 값 있음 {100 * v.size / d.size:.0f}%"
          + (f", 거리 {np.percentile(v, 5):.0f}~{np.percentile(v, 95):.0f} mm" if v.size else ""))
    lo, hi = (np.percentile(v, 2), np.percentile(v, 98)) if v.size else (0, 1)
    c = np.clip((d.astype(np.float32) - lo) / max(1, hi - lo) * 255, 0, 255).astype(np.uint8)
    c = cv2.applyColorMap(c, cv2.COLORMAP_JET); c[d == 0] = 0
    cv2.imwrite("/tmp/seam_depth.jpg", c)
    print("[뎁스] -> /tmp/seam_depth.jpg (검정 = 값 없음)")
else:
    print("[뎁스] 영상 없음")
rclpy.shutdown()
