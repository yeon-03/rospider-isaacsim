#!/usr/bin/env python3
"""seam_find.py - ㄴ자 안쪽 모서리(용접선)를 카메라로 직접 찾아 '태그 중심에서 몇 cm 아래'인지 잰다.

세 가지로 서로 확인한다:
  1) 태그: 지금처럼 태그 중심에서 --prior_cm (laser_kin.SEAM_CM, 10.5) 아래라고 가정 -> 찾을 범위(±--band_cm)만 정함
  2) 컬러: 세운 면과 바닥 면의 밝기 경계 (열마다 세로 밝기 변화가 가장 큰 곳 -> 직선 맞춤)
  3) 뎁스: 안쪽 모서리가 카메라에서 가장 멂 (열마다 가장 먼 곳 -> 직선 맞춤)
화면의 선을 태그로 구한 판 평면에 올려서 cm 로 바꾼다.

판정
  컬러로 찾음, 태그 가정과 --max_prior_cm 이내, (뎁스도 찾았으면) 컬러와 --max_depth_cm 이내 -> 코드 0, 'SEAM_CM=컬러값'
  컬러 못 찾음                                                         -> 코드 3 (태그 가정으로 긋기)
  차이가 큼 (태그가 떨어졌거나 엉뚱한 선)                               -> 코드 4 (긋지 말 것)
결과: /tmp/seam_find.json, 확인용 그림 /tmp/seam_find.jpg (초록 = 컬러 선, 빨강 = 뎁스 선, 파랑 = 태그 가정)

사용 (레이저 자세에서. weld_fast.sh 가 tag_line.py --show 뒤에 부름):
  python3 ~/laser/seam_find.py
"""
import argparse, json, sys, time, os
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import laser_kin as K

ap = argparse.ArgumentParser()
ap.add_argument("--prior_cm", type=float, default=K.SEAM_CM, help="태그 중심 -> 용접선 가정 [cm]")
ap.add_argument("--band_cm", type=float, default=2.5, help="가정 위아래로 이만큼만 찾음 [cm]")
ap.add_argument("--half_cm", type=float, default=12.0, help="태그 가운데에서 좌우로 이만큼 [cm] (긋는 길이)")
ap.add_argument("--max_prior_cm", type=float, default=1.5, help="태그 가정과 이보다 다르면 중단")
ap.add_argument("--max_depth_cm", type=float, default=1.0, help="컬러와 뎁스가 이보다 다르면 중단")
ap.add_argument("--min_inlier", type=float, default=0.6, help="직선에 맞는 열 비율 최소")
ap.add_argument("--measure_s", type=float, default=1.0)
a = ap.parse_args()

import cv2, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image

io = K.IO("seam_find")
dep = {}


def on_depth(m):
    if m.encoding in ("16UC1", "mono16"):
        dep["d"] = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width].copy()


q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=2)
io.node.create_subscription(Image, "/depth_cam/depth/image_raw", on_depth, q)

out = {"prior_cm": a.prior_cm}


def finish(code, msg):
    out["code"], out["msg"] = code, msg
    json.dump(out, open("/tmp/seam_find.json", "w"), ensure_ascii=False, indent=1)
    print(f"[용접선 찾기] {msg}", flush=True)
    if code == 0:
        print(f"SEAM_CM={out['seam_cm']:.2f}", flush=True)
    io.close(); sys.exit(code)


tg = io.tag(a.measure_s)
img = io.frame(time.monotonic())
if tg is None or img is None:
    finish(3, "태그나 영상 없음 -> 태그 가정으로")
tc, Rc, _ = tg
up, side, nrm = -Rc[:, 1], Rc[:, 0], Rc[:, 2]          # 카메라 좌표: 인쇄된 위, 가로, 판 법선
Km = io.Kmat(img); Ki = np.linalg.inv(Km)
H, W = img.shape[:2]


def proj(P):
    p = Km @ P
    return p[:2] / p[2]


def below_cm(u, v):
    """화소 (u, v) 를 판 평면에 올려 '태그 중심에서 아래로 몇 cm' 와 '가로 몇 cm'."""
    r = Ki @ np.array([u, v, 1.0]); t = (nrm @ tc) / (nrm @ r); P = t * r
    return (tc - P) @ up * 100, (P - tc) @ side * 100


# 찾을 범위: 가정한 선의 위아래 ±band, 좌우 ±half (화면 좌표로)
cols, lo, hi = [], [], []
for s in np.linspace(-a.half_cm, a.half_cm, 60) / 100:
    top = proj(tc - (a.prior_cm - a.band_cm) / 100 * up + s * side)
    bot = proj(tc - (a.prior_cm + a.band_cm) / 100 * up + s * side)
    u = int(round((top[0] + bot[0]) / 2))
    r0, r1 = int(max(0, min(top[1], bot[1]))), int(min(H - 1, max(top[1], bot[1])))
    if 2 <= u < W - 2 and r1 - r0 >= 5:
        cols.append(u); lo.append(r0); hi.append(r1)
if len(cols) < 15:
    finish(3, "찾을 범위가 화면 밖 -> 태그 가정으로")
out["band_px"] = [int(np.median(lo)), int(np.median(hi))]


def fit(pts):
    """(u, v) 점들에 직선 v = a u + b (RANSAC). -> (a, b, 맞는 점 표시) 또는 None."""
    pts = np.asarray(pts, float)
    if len(pts) < 10:
        return None
    rng = np.random.default_rng(0); best = None
    for _ in range(200):
        i, j = rng.choice(len(pts), 2, replace=False)
        if pts[i, 0] == pts[j, 0]:
            continue
        sl = (pts[j, 1] - pts[i, 1]) / (pts[j, 0] - pts[i, 0]); b = pts[i, 1] - sl * pts[i, 0]
        inl = np.abs(pts[:, 1] - (sl * pts[:, 0] + b)) < 2.5
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.mean() < a.min_inlier:
        return None
    sl, b = np.polyfit(pts[best, 0], pts[best, 1], 1)
    return sl, b, best


def seam_from(line):
    sl, b, _ = line
    vals = [below_cm(u, sl * u + b) for u in cols]
    return float(np.median([v[0] for v in vals])), vals


# 2) 컬러 경계
g = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (0, 0), 2).astype(np.float32)
dy = np.abs(cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=5))
pts = [(u, r0 + int(np.argmax(dy[r0:r1 + 1, u]))) for u, r0, r1 in zip(cols, lo, hi)]
rgb_line = fit(pts)

# 3) 뎁스: 열마다 가장 먼 곳 (값 없는 칸 제외, 잡음 줄이려고 가운데값 필터)
dep_line = None
if "d" in dep and dep["d"].shape[:2] == (H, W):
    d = cv2.medianBlur(dep["d"], 5).astype(np.float32)
    dp = []
    for u, r0, r1 in zip(cols, lo, hi):
        c = d[r0:r1 + 1, u]
        if (c > 0).mean() > 0.7:
            dp.append((u, r0 + int(np.argmax(np.where(c > 0, c, 0)))))
    dep_line = fit(dp)

vis = img.copy()
for u, r0, r1 in zip(cols, lo, hi):
    cv2.line(vis, (u, r0), (u, r1), (80, 80, 80), 1)
p0, p1 = proj(tc - a.prior_cm / 100 * up - a.half_cm / 100 * side), proj(tc - a.prior_cm / 100 * up + a.half_cm / 100 * side)
cv2.line(vis, tuple(map(int, p0)), tuple(map(int, p1)), (255, 0, 0), 1)
for line, col in ((rgb_line, (0, 255, 0)), (dep_line, (0, 0, 255))):
    if line:
        sl, b, _ = line
        cv2.line(vis, (cols[0], int(sl * cols[0] + b)), (cols[-1], int(sl * cols[-1] + b)), col, 2)
cv2.imwrite("/tmp/seam_find.jpg", vis)

if rgb_line is None:
    finish(3, f"컬러로 모서리 못 찾음 -> 태그 가정({a.prior_cm:.1f}cm)으로")
s_rgb, vals = seam_from(rgb_line)
# 선 기울기: 왼쪽 끝과 오른쪽 끝의 아래 거리 차이 (판에서 수평이 아니면)
tilt = float(np.polyfit([v[1] for v in vals], [v[0] for v in vals], 1)[0] * 2 * a.half_cm)
out.update(seam_cm=round(s_rgb, 2), rgb_cm=round(s_rgb, 2), rgb_inlier=round(float(rgb_line[2].mean()), 2),
           tilt_cm_over_line=round(tilt, 2))
msg = f"컬러 {s_rgb:.2f}cm (맞는 열 {rgb_line[2].mean():.0%})"
if dep_line is not None:
    s_dep, _ = seam_from(dep_line)
    out.update(depth_cm=round(s_dep, 2), depth_inlier=round(float(dep_line[2].mean()), 2))
    msg += f", 뎁스 {s_dep:.2f}cm"
    if abs(s_dep - s_rgb) > a.max_depth_cm:
        finish(4, msg + f" -> 컬러·뎁스가 {abs(s_dep - s_rgb):.1f}cm 다름: 긋지 않음")
else:
    msg += ", 뎁스 못 찾음"
msg += f", 태그 가정 {a.prior_cm:.1f}cm (차이 {s_rgb - a.prior_cm:+.2f})"
if abs(s_rgb - a.prior_cm) > a.max_prior_cm:
    finish(4, msg + " -> 태그 가정과 너무 다름: 긋지 않음 (태그 위치·판 확인)")
finish(0, msg)
