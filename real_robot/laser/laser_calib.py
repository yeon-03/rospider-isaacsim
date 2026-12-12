#!/usr/bin/env python3
"""laser_calib.py - 카메라로 레이저 점을 보고 '레이저가 실제로 나가는 직선' 을 재서 ~/laser/laser_ray.json 에 저장.

레이저와 카메라는 둘 다 link4 에 고정 -> link4 에서 본 레이저 직선은 늘 같다. 한 번 재면 된다
(레이저를 그리퍼에 다시 물리면 다시 잴 것).

순서 (21번을 --steps 만큼 바꿔 가며 몇 번):
  레이저 끈 영상 -> 켠 영상 -> 빨간색 차이로 점 픽셀 -> 그 픽셀 시선과 태그 판 평면의 교점 = 점의 3D 위치
  -> link4 좌표로 바꿈 -> link4 원점(22번 축)에서 각 점으로의 방향 평균 = 레이저 방향
점은 세로판(태그 있는 판) 위에 있어야 한다 (출력의 '용접선 위 높이' 가 + 여야 함).

사용 (로봇, 카메라 켜진 상태, 앉은 채로 가능):  python3 ~/laser/laser_calib.py
"""
import argparse, json, math, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import laser_kin as K

ap = argparse.ArgumentParser()
ap.add_argument("--steps", default="0,12,24", help="21번을 laser_pose 값에서 몇 칸씩 (+ = 레이저 위로)")
ap.add_argument("--thr", type=int, default=50, help="빨간색 차이 문턱")
ap.add_argument("--dry", action="store_true", help="저장 안 함")
a = ap.parse_args()

pose = {int(k): int(v) for k, v in json.load(open(K.POSE_FILE)).items() if k.isdigit()}
io = K.IO("laser_calib")
cv2 = io.cv2
h = io.hot((K.PAN, K.J21, K.J22, K.J23))
if h:
    io.close(); sys.exit(f"{h[0]}번 {h[1]}°C: 식힌 뒤 다시")
p19 = io.read(K.PAN)[0] or pose[K.PAN]
pose[K.PAN] = p19

pts, rows = [], []
out_dir = os.path.expanduser("~/laser/calib_img"); os.makedirs(out_dir, exist_ok=True)
try:
    io.send(2.0, list(pose.items())); io.spin(2.3)
    for k, st in enumerate(int(x) for x in a.steps.split(",")):
        io.send(0.8, [(K.J21, pose[K.J21] + st)]); io.spin(1.2)
        tg = io.tag(1.0)
        if tg is None:
            print(f"[{k}] 태그 안 보임 -> 건너뜀", flush=True); continue
        tc, Rc, nt = tg
        off = io.frame(time.monotonic())
        io.laser(True)
        on = io.frame(time.monotonic() + 0.2)
        io.laser(False)
        if off is None or on is None:
            print(f"[{k}] 영상 없음", flush=True); continue
        diff = (on.astype(int) - off.astype(int)).max(axis=2)        # 색과 상관없이 (레이저는 초록)
        mask = (diff > a.thr).astype(np.uint8)
        nlab, lab, stats, cent = cv2.connectedComponentsWithStats(mask)
        if nlab < 2:
            cv2.imwrite(f"{out_dir}/miss_{k}.jpg", on)
            print(f"[{k}] 레이저 점 못 찾음 (최대 차이 {diff.max()}) -> {out_dir}/miss_{k}.jpg", flush=True); continue
        j = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        u, v = cent[j]
        ray = np.linalg.inv(io.Kmat(on)) @ np.array([u, v, 1.0])
        n = Rc[:, 2]
        P = ray * (n @ tc) / (n @ ray)                         # 카메라 좌표의 점
        up = -Rc[:, 1]                                          # 인쇄된 태그의 위 방향
        above = (P - tc) @ up + K.SEAM_CM / 100
        P4 = (K.L4_CAM @ np.append(P, 1))[:3]                   # link4 좌표
        q = {i: io.read(i)[0] for i in (K.PAN, K.J21, K.J22)}
        cv2.circle(on, (int(u), int(v)), 10, (0, 255, 0), 2)
        cv2.imwrite(f"{out_dir}/dot_{k}.jpg", on)
        print(f"[{k}] 21번 {q[K.J21]}: 점 픽셀 ({u:.0f},{v:.0f}) 크기 {stats[j, cv2.CC_STAT_AREA]}, 카메라에서 {np.linalg.norm(P)*100:.1f}cm,"
              f" 용접선 위 {above*100:+.1f}cm | link4 좌표 {np.round(P4*100, 1)} cm", flush=True)
        if above < 0.3e-2:
            print(f"[{k}] 점이 세로판 아래(바닥판)일 수 있음 -> 안 씀", flush=True); continue
        pts.append(P4); rows.append(dict(step=st, pix=[float(u), float(v)], p4=P4.tolist(), servo=q, above_cm=above * 100))
finally:
    io.laser(False)
    io.send(1.0, list(pose.items())); time.sleep(1.1)
    io.unload(K.PAN)

if len(pts) < 2:
    io.close(); sys.exit(f"점 {len(pts)}개뿐: 저장 안 함")
pts = np.array(pts)
ds = np.array([p / np.linalg.norm(p) for p in pts])           # link4 원점에서 각 점 방향
d = ds.mean(axis=0); d /= np.linalg.norm(d)
spread = max(math.degrees(math.acos(min(1, x @ d))) for x in ds)
c = pts.mean(axis=0); _, sv, vt = np.linalg.svd(pts - c, full_matrices=False)
model = np.array([0, 0, 1.0])
ang = math.degrees(math.acos(min(1, d @ model)))
print(f"[결과] 레이저 방향(link4) {np.round(d, 3)} | 모델(0,0,1)과 {ang:.1f}° 차이 | 점끼리 방향 차 최대 {spread:.2f}°", flush=True)
print(f"       (참고) 점들 직선 맞춤 방향 {np.round(vt[0] * np.sign(vt[0] @ d), 3)}, 점 퍼짐 {sv[0]*100:.1f}cm", flush=True)
if spread > 1.5:
    print("       방향 차가 큼: 레이저가 link4 원점에서 옆으로 떨어져 있을 수 있음 (출발점 가정 오차)", flush=True)
if not a.dry:
    json.dump({"o": [0, 0, 0], "d": d.tolist(), "angle_from_model_deg": ang, "spread_deg": spread, "points": rows,
               "time": time.strftime("%Y-%m-%d %H:%M:%S")}, open(K.RAY_FILE, "w"), indent=1)
    print(f"[저장] {K.RAY_FILE}", flush=True)
io.close()
