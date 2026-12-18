#!/usr/bin/env python3
"""weld_view.py - 실시간 화면용: 카메라 영상에 태그 사각형과 목표 용접선을 그려 /weld_view 로 보낸다.

 * 태그: 큰 태그(ID 2) 파랑, 작은 태그(ID 1) 초록 사각형 + 거리
 * 작은 태그가 보이면: 태그 중심에서 인쇄된 아래쪽으로 SEAM_CM 내려간 25cm 선 (tag_line.py 와 같은 기준, 빨강)
   weld_fast.sh SEAM=1 로 seam_find.py 가 모서리를 찾았으면 그 위치도 노랑 선으로 (/tmp/seam_find.json, 10분 안 것만)
   tag_line 의 --level / --tilt_cm 보정은 팔 좌표에서 하는 것이라 여기 선은 태그 방향 그대로 (차이 0.5cm 이하)
보기: http://<로봇IP>:8080/stream_viewer?topic=/weld_view   (영상 서버는 cam_keep.sh 가 켬)
"""
import json, os, sys, time
import numpy as np
import cv2, rclpy, rclpy.executors
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.expanduser("~/aruco_stop"))
from big_marker_lead import DEF_K, TagDetector, to_bgr
import laser_kin as K

SMALL, BIG = 1, 2
LEN = {SMALL: 0.035, BIG: 0.15}
COL = {SMALL: (0, 220, 0), BIG: (255, 120, 0)}
HALF = 0.125
MAX_HZ = 6.0      # 젯슨 CPU: cam_track / align 도 같은 영상으로 태그를 찾음

rclpy.init(); n = rclpy.create_node("weld_view")
Kv, det = list(DEF_K), TagDetector()
pub = n.create_publisher(Image, "/weld_view", 1)
last = 0.0


def Kmat(img):
    h, w = img.shape[:2]; sx, sy = w / Kv[4], h / Kv[5]
    return np.array([[Kv[0] * sx, 0, Kv[2] * sx], [0, Kv[1] * sy, Kv[3] * sy], [0, 0, 1]])


def on_info(m):
    if m.k[0] > 0:
        Kv[:] = [m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height]


def draw(img):
    Km = Kmat(img)
    for tid, c in det.detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)):
        if tid not in LEN:
            continue
        pts = np.asarray(c, np.float64).reshape(4, 2)
        cv2.polylines(img, [pts.astype(np.int32)], True, COL[tid], 3)
        h = LEN[tid] / 2
        obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)
        ok, rv, tv = cv2.solvePnP(obj, pts, Km, None, flags=getattr(cv2, "SOLVEPNP_IPPE_SQUARE", 0))
        if not ok:
            continue
        tv = tv.ravel()
        x0, y0 = pts.min(axis=0).astype(int)
        cv2.putText(img, f"{'small' if tid == SMALL else 'big'} {np.linalg.norm(tv)*100:.0f}cm", (x0, max(15, y0 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, COL[tid], 2)
        if tid != SMALL:
            continue
        R = cv2.Rodrigues(rv)[0]
        up, side = -R[:, 1], R[:, 0]          # 인쇄된 위 = -y (laser_kin.IO.tag 설명)
        if side[0] < 0:
            side = -side
        lines = [(K.SEAM_CM, (0, 0, 255), "seam")]
        fc = found_cm()
        if fc is not None:
            lines.append((fc, (0, 255, 255), f"found {fc:.1f}"))
        for cm, col, label in lines:
            seam = tv - cm / 100 * up
            ends = np.array([seam - HALF * side, seam + HALF * side])
            uv, _ = cv2.projectPoints(ends, np.zeros(3), np.zeros(3), Km, None)
            p, q = (tuple(int(v) for v in u) for u in uv.reshape(2, 2))
            cv2.line(img, p, q, col, 2)
            for e in (p, q):
                cv2.circle(img, e, 5, col, -1)
            cv2.putText(img, label, (q[0] - 90, q[1] + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    return img


SEAM_JSON = "/tmp/seam_find.json"


def found_cm():
    """seam_find.py (weld_fast.sh SEAM=1) 가 최근 10분 안에 모서리를 찾았으면 그 '태그 아래 cm'. 아니면 None."""
    try:
        if time.time() - os.path.getmtime(SEAM_JSON) > 600:
            return None
        d = json.load(open(SEAM_JSON))
        return float(d["seam_cm"]) if d.get("code") == 0 else None
    except (OSError, ValueError, KeyError):
        return None


def on_img(m):
    global last
    t = time.monotonic()
    if t - last < 1.0 / MAX_HZ:
        return
    last = t
    try:
        img = draw(to_bgr(m))
    except ValueError:
        return
    o = Image(); o.header = m.header; o.height, o.width = img.shape[:2]; o.encoding = "bgr8"
    o.step = o.width * 3; o.data = img.tobytes(); pub.publish(o)


q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
n.create_subscription(Image, "/depth_cam/rgb/image_raw", on_img, q)
n.create_subscription(CameraInfo, "/depth_cam/rgb/camera_info", on_info, q)
try:
    rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
