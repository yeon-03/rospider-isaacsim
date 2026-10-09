"""팔(joint1~joint5)이 용접선에 닿는지 확인 (확인용, 아무것도 수정하지 않음)

rospider.urdf에서 팔 관절 원점, 축, 한계를 읽어 FK를 만들고, joint2~4를 격자로 훑어서
"어깨 축(joint1)에서 수평 거리 r, 바닥에서 높이 z"에 팁이 닿는지 표로 만든다.
joint1은 한계가 ±180°라서 방향은 전부 덮는 것으로 본다. joint5는 0으로 둔다.

자세 두 가지를 같이 본다.
  자유: 팁 위치만 맞으면 됨
  고정: 공구 축(end_effector_link +z)이 수직 아래에서 --tilt 도만큼 기운 방향(±--tol 도)

계산만 하는 것: 도달 표, 몸 위치 표 (충돌, 토크, 처짐은 안 봄)
--sim을 주면 Isaac Sim 5.1 headless로 몇 자세를 실제로 보내서 FK와 비교한다.

실행:
    source env_isaacsim51/bin/activate
    python scripts/check_ik_reach.py                                  # 높이별 도달 표
    python scripts/check_ik_reach.py --seam 0.3 -0.4 0.0 0.3 0.4 0.0  # 용접선 (world, m)
    OMNI_KIT_ACCEPT_EULA=YES python scripts/check_ik_reach.py --sim

용접선은 --seam으로 주거나, scripts/weld_scene.py에 SEAM_START, SEAM_END (x, y, z 튜플)이 있으면 거기서 읽는다.
weld_tip은 --tip-offset (end_effector_link 기준, m) 또는 weld_scene.py의 WELD_TIP_OFFSET. 없으면 end_effector_link 자체.
"""
import argparse
import ast
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARM = ["joint1", "joint2", "joint3", "joint4", "joint5"]

parser = argparse.ArgumentParser()
parser.add_argument("--urdf", default=os.path.join(ROOT, "rospider.urdf"))
parser.add_argument("--scene", default=os.path.join(ROOT, "scripts", "weld_scene.py"))
parser.add_argument("--seam", type=float, nargs=6, metavar=("X0", "Y0", "Z0", "X1", "Y1", "Z1"))
parser.add_argument("--tip-offset", type=float, nargs=3, metavar=("X", "Y", "Z"))
parser.add_argument("--base-z", type=float, default=0.0196,
                    help="base_footprint 높이(m). 기본값은 capture_rgbd.py 실행에서 나온 값(다리 0도로 서 있을 때)")
parser.add_argument("--length", type=float, default=0.8, help="--seam이 없을 때 가정하는 수평 용접선 길이(m)")
parser.add_argument("--heights", type=float, nargs="+", default=[0.0, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30])
parser.add_argument("--step-cm", type=float, default=5.0, help="용접선을 나누는 간격(cm)")
parser.add_argument("--side", type=float, default=1.0, choices=[1.0, -1.0], help="몸을 두는 쪽 (용접선 진행 방향의 왼쪽 +1, 오른쪽 -1)")
parser.add_argument("--min-dist", type=float, default=0.0,
                    help="어깨 축을 용접선에서 최소 이만큼(m) 띄움. 판이나 벽에 몸이 겹치지 않게 할 때 씀 (충돌 계산은 안 함)")
parser.add_argument("--tilt", type=float, default=0.0, help="고정 자세: 수직 아래에서 바깥쪽으로 기운 각도(도)")
parser.add_argument("--tol", type=float, default=5.0, help="고정 자세 허용 오차(도)")
parser.add_argument("--grid-deg", type=float, default=2.0, help="joint2~4 격자 간격(도)")
parser.add_argument("--sim", action="store_true", help="Isaac Sim headless로 몇 자세를 실제로 확인")
parser.add_argument("--sim-z", type=float, default=0.05, help="--sim에서 가장 먼 자세를 고를 팁 높이(m)")
parser.add_argument("--usd", default=os.path.join(ROOT, "usd51", "rospider.usd"))
parser.add_argument("--seam-z", type=float, help="용접선 높이(m)만 바꿔서 봄 (weld_scene.py 값 대신)")
parser.add_argument("--z-sweep", type=float, nargs="+", metavar="Z",
                    help="용접선 높이를 바꿔 가며 비교: 한 자리에서 닿는 길이, 용접봉 기울기, 카메라와 용접선 중점 거리")
parser.add_argument("--base-xy", type=float, nargs=2, default=[0.0089, 0.0089],
                    help="--z-sweep에서 몸(base_footprint) 위치. 기본값은 원점에 놓았을 때 시뮬에서 내려앉은 자리")
parser.add_argument("--cam-min", type=float, default=0.15, help="카메라 최소 측정 거리(m)")
args = parser.parse_args()

BIN = 0.005  # r, z 칸 크기 (m)


# ---------------- URDF ----------------
def rpy_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_mat(axis, q):
    """Rodrigues. q는 배열 -> (..., 3, 3)"""
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    q = np.asarray(q, dtype=float)[..., None, None]
    return np.eye(3) + np.sin(q) * K + (1.0 - np.cos(q)) * (K @ K)


def load_chain(path, tip="end_effector_link"):
    """루트 링크에서 tip까지의 조인트 목록 [(이름, 종류, xyz, R_rpy, 축, (하한, 상한))]"""
    root = ET.parse(path).getroot()
    by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
    chain = []
    link = tip
    while link in by_child:
        j = by_child[link]
        o = j.find("origin")
        xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
        rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
        ax = j.find("axis")
        lim = j.find("limit")
        chain.append((
            j.get("name"), j.get("type"), np.array(xyz), rpy_mat(*rpy),
            [float(v) for v in ax.get("xyz").split()] if ax is not None else None,
            (float(lim.get("lower")), float(lim.get("upper"))) if lim is not None else None,
        ))
        link = j.find("parent").get("link")
    return link, chain[::-1]


def fk(chain, q, tip_offset):
    """q: {조인트 이름: 배열(서로 broadcast 가능)} -> (팁 위치 (...,3), 공구 축 (...,3)), 루트 링크 기준"""
    R = np.eye(3)
    p = np.zeros(3)
    for name, typ, xyz, Rrpy, axis, _ in chain:
        p = p + R @ xyz
        R = R @ Rrpy
        if typ != "fixed":
            R = R @ axis_mat(axis, q.get(name, 0.0))
    return p + R @ np.asarray(tip_offset, dtype=float), R @ np.array([0.0, 0.0, 1.0])


def fk_full(chain, q):
    """q: {조인트 이름: 배열} -> (끝 링크 위치 (...,3), 회전 (...,3,3)), 루트 링크 기준"""
    R = np.eye(3)
    p = np.zeros(3)
    for name, typ, xyz, Rrpy, axis, _ in chain:
        p = p + R @ xyz
        R = R @ Rrpy
        if typ != "fixed":
            R = R @ axis_mat(axis, q.get(name, 0.0))
    return p, R


def read_scene(path):
    """weld_scene.py를 실행하지 않고 상수만 읽는다"""
    out = {}
    if not os.path.isfile(path):
        return out
    for node in ast.parse(open(path).read()).body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            if node.targets[0].id in ("SEAM_START", "SEAM_END", "WELD_TIP_OFFSET"):
                try:
                    out[node.targets[0].id] = [float(v) for v in ast.literal_eval(node.value)]
                except Exception:  # noqa: BLE001
                    pass
    return out


root_link, chain = load_chain(args.urdf)
_, cam_chain = load_chain(args.urdf, tip="depth_cam_frame")   # 손목 카메라 광학 프레임 (+Z 전방, +X 오른쪽, +Y 아래)
limits = {n: lim for n, t, _, _, _, lim in chain if t != "fixed"}
missing = [n for n in ARM if n not in limits]
if missing:
    raise SystemExit(f"[중단] URDF에서 팔 관절을 못 찾음: {missing}")

scene = read_scene(args.scene)
tip_offset = args.tip_offset or scene.get("WELD_TIP_OFFSET") or [0.0, 0.0, 0.0]
tip_src = "--tip-offset" if args.tip_offset else ("weld_scene.py" if "WELD_TIP_OFFSET" in scene else "없음 → end_effector_link 자체를 팁으로 봄")
seam = None
if args.seam:
    seam, seam_src = (np.array(args.seam[:3]), np.array(args.seam[3:])), "--seam"
elif "SEAM_START" in scene and "SEAM_END" in scene:
    seam, seam_src = (np.array(scene["SEAM_START"]), np.array(scene["SEAM_END"])), "weld_scene.py"

if args.seam_z is not None and seam is not None:
    seam = (np.array([seam[0][0], seam[0][1], args.seam_z]), np.array([seam[1][0], seam[1][1], args.seam_z]))

print("== 입력 ==")
print(f"URDF: {args.urdf} (루트 {root_link})")
for n in ARM:
    j = next(c for c in chain if c[0] == n)
    print(f"  {n}: 원점 {np.round(j[2], 4).tolist()} 축 {j[4]} 한계 {math.degrees(j[5][0]):.1f}~{math.degrees(j[5][1]):.1f}°")
print(f"  end_effector_joint 원점: {np.round(chain[-1][2], 4).tolist()}")
print(f"weld_scene.py: {'있음' if os.path.isfile(args.scene) else '없음'} ({args.scene})")
print(f"팁 오프셋: {tip_offset} ({tip_src})")
print(f"base_footprint 높이: {args.base_z} m")

# ---------------- 도달 표 ----------------
# joint1 축 위치 (루트 링크 기준). 팁까지 수평 거리 r은 이 축에서 잰다.
sh_p = np.zeros(3)
sh_R = np.eye(3)
for name, typ, xyz, Rrpy, axis, _ in chain:
    sh_p = sh_p + sh_R @ xyz
    sh_R = sh_R @ Rrpy
    if name == "joint1":
        break
SHOULDER_X, SHOULDER_Y = float(sh_p[0]), float(sh_p[1])

g = math.radians(args.grid_deg)
grids = [np.arange(limits[n][0], limits[n][1] + 1e-9, g) for n in ("joint2", "joint3", "joint4")]
n2, n3, n4 = (len(x) for x in grids)
r_all = np.empty((n2, n3, n4), dtype=np.float32)
z_all = np.empty((n2, n3, n4), dtype=np.float32)
t_all = np.empty((n2, n3, n4), dtype=np.float32)   # 공구 축 기울기(도). 0 = 수직 아래, +90 = 바깥쪽 수평
for i, q2 in enumerate(grids[0]):
    p, a = fk(chain, {"joint2": q2, "joint3": grids[1][:, None], "joint4": grids[2][None, :]}, tip_offset)
    dx, dy = p[..., 0] - SHOULDER_X, p[..., 1] - SHOULDER_Y
    sgn = np.sign(dx + 1e-12)                            # 어깨 뒤쪽으로 넘어간 자세는 음수
    r_all[i] = np.hypot(dx, dy) * sgn
    z_all[i] = p[..., 2] + args.base_z
    t_all[i] = np.degrees(np.arctan2(a[..., 0] * sgn, -a[..., 2]))

R_MAX = float(np.abs(r_all).max()) + BIN
Z_MIN, Z_MAX = float(z_all.min()) - BIN, float(z_all.max()) + BIN
NR, NZ = int(R_MAX / BIN) + 2, int((Z_MAX - Z_MIN) / BIN) + 2


def build(mask):
    m = np.zeros((NR, NZ), dtype=bool)
    # 뒤로 넘어간 자세(r<0)는 joint1을 180° 돌린 것과 같은 위치라 |r|로 합친다
    m[(np.abs(r_all[mask]) / BIN).astype(int), ((z_all[mask] - Z_MIN) / BIN).astype(int)] = True
    # 격자 간격 때문에 생기는 한 칸짜리 구멍 메우기 (r 방향)
    m[1:-1] |= m[:-2] & m[2:]
    return m


tilt_err = np.abs((t_all - args.tilt + 180.0) % 360.0 - 180.0)
MAPS = {"자유": build(np.ones(r_all.shape, dtype=bool)), "고정": build(tilt_err <= args.tol)}


def reach(mode, r, z):
    ri, zi = (np.asarray(r) / BIN).astype(int), ((np.asarray(z) - Z_MIN) / BIN).astype(int)
    ok = (ri >= 0) & (ri < NR) & (zi >= 0) & (zi < NZ)
    out = np.zeros(ok.shape, dtype=bool)
    out[ok] = MAPS[mode][ri[ok], zi[ok]]
    return out


def r_ranges(mode, z):
    zi = int((z - Z_MIN) / BIN)
    if not 0 <= zi < NZ:
        return []
    col = MAPS[mode][:, zi]
    out, start = [], None
    for i, v in enumerate(col):
        if v and start is None:
            start = i
        if not v and start is not None:
            out.append((start * BIN, i * BIN))
            start = None
    return out


def fmt_ranges(rs):
    return ", ".join(f"{a * 100:.1f}~{b * 100:.1f}" for a, b in rs) if rs else "안 닿음"


print(f"\n== 계산: 팁 높이별 닿는 수평 거리 (어깨 축 기준, cm). 격자 {args.grid_deg}°, 칸 {BIN * 1000:.0f}mm ==")
print(f"고정 자세 = 공구 축이 수직 아래에서 {args.tilt}° (±{args.tol}°)")
print(f"{'팁 높이(cm)':>10} | {'자유':<28} | 고정")
for z in args.heights:
    print(f"{z * 100:>12.0f} | {fmt_ranges(r_ranges('자유', z)):<28} | {fmt_ranges(r_ranges('고정', z))}")


# ---------------- 몸 위치 표 ----------------
def plan(p0, p1, mode):
    """용접선 p0→p1을 step마다 나누고, 앞에서부터 가장 길게 덮는 몸 위치를 차례로 고른다.
    반환: [(구간 시작 cm, 구간 끝 cm, 어깨 xy, base_footprint xy, yaw 도, 떨어진 거리 m)], 못 닿는 구간 [(시작, 끝)]"""
    d = p1 - p0
    L = float(np.linalg.norm(d))
    u = d / L
    h = np.array([u[0], u[1]])
    if np.linalg.norm(h) < 1e-6:
        raise SystemExit("[중단] 수직 용접선은 이 표로 못 봄 (몸을 둘 방향을 정할 수 없음)")
    h = h / np.linalg.norm(h)
    nrm = args.side * np.array([-h[1], h[0]])            # 몸을 두는 쪽 (수평)
    step = args.step_cm / 100.0
    s = np.arange(0.0, L + 1e-9, step)
    pts = p0[None, :] + s[:, None] * u[None, :]
    s0s = np.arange(-R_MAX, L + R_MAX, 0.01)             # 몸 위치: 용접선을 따라 잰 거리
    ds = np.arange(args.min_dist, R_MAX, 0.01)           # 몸 위치: 용접선에서 떨어진 거리 (어깨 축 기준)
    foot = p0[None, :2] + (s0s[:, None] * np.linalg.norm(u[:2])) * h[None, :]
    stops, gaps = [], []
    i = 0
    while i < len(s):
        best = None
        for dd in ds:
            sh = foot + dd * nrm[None, :]                                    # (S, 2)
            rr = np.linalg.norm(pts[None, :, :2] - sh[:, None, :], axis=2)   # (S, P)
            ok = reach(mode, rr, np.broadcast_to(pts[None, :, 2], rr.shape))
            run = np.zeros(len(s0s), dtype=int)                              # i부터 연속으로 닿는 점 개수
            alive = np.ones(len(s0s), dtype=bool)
            for k in range(i, len(s)):
                alive &= ok[:, k]
                if not alive.any():
                    break
                run[alive] += 1
            j = int(run.argmax())
            if run[j] > 0 and (best is None or run[j] > best[0]):
                best = (int(run[j]), sh[j].copy(), float(dd))
        if best is None:
            if gaps and abs(gaps[-1][1] - s[i] * 100) < 1e-6:
                gaps[-1] = (gaps[-1][0], s[min(i + 1, len(s) - 1)] * 100)
            else:
                gaps.append((s[i] * 100, s[min(i + 1, len(s) - 1)] * 100))
            i += 1
            continue
        nrun, sh, dd = best
        base = sh + SHOULDER_X * nrm                      # 몸이 용접선을 정면으로 볼 때 base_footprint 위치
        yaw = math.degrees(math.atan2(-nrm[1], -nrm[0]))
        stops.append((s[i] * 100, s[i + nrun - 1] * 100, sh, base, yaw, dd))
        i += nrun
    return stops, gaps


def print_plan(p0, p1, title):
    print(f"\n== 계산: {title} ==")
    print(f"용접선 {np.round(p0, 3).tolist()} → {np.round(p1, 3).tolist()}, 길이 {np.linalg.norm(p1 - p0) * 100:.0f}cm, {args.step_cm:.0f}cm 간격으로 확인")
    for mode in ("자유", "고정"):
        stops, gaps = plan(p0, p1, mode)
        print(f"[{mode}] 몸 위치 {len(stops)}곳" + ("" if not gaps else f", 못 닿는 구간 {len(gaps)}곳"))
        print(f"  {'구간(cm)':>12} | {'어깨 축 x, y (m)':>18} | {'base_footprint x, y (m)':>24} | {'yaw(°)':>7} | 선에서 거리(cm)")
        for a, b, sh, base, yaw, dd in stops:
            print(f"  {a:>5.0f}~{b:<6.0f} | {sh[0]:>8.3f}, {sh[1]:>7.3f} | {base[0]:>11.3f}, {base[1]:>10.3f} | {yaw:>7.1f} | {dd * 100:.0f}")
        for a, b in gaps:
            print(f"  {a:>5.0f}~{b:<6.0f} | 어느 몸 위치에서도 안 닿음")


def span(mode, z, d):
    """수평 용접선(높이 z)에서 어깨 축을 d만큼 띄웠을 때, 몸을 안 옮기고 이어서 닿는 가장 긴 길이(m)"""
    s = np.arange(-R_MAX, R_MAX + 1e-9, 0.005)
    ok = reach(mode, np.hypot(s, d), np.full(s.shape, z))
    best = run = 0
    for v in ok:
        run = run + 1 if v else 0
        best = max(best, run)
    return max(0, best - 1) * 0.005


# ---------------- 용접선 높이 비교 ----------------
# 손목 카메라: Aurora930 Pro 사양표 기준 (capture_rgbd.py와 같은 값)
CAM_W, CAM_H, CAM_HFOV_DEG = 640, 400, 74.0
CAM_FX = (CAM_W / 2.0) / math.tan(math.radians(CAM_HFOV_DEG / 2.0))


def in_image(c):
    """카메라 광학 프레임 좌표 c (..., 3) -> 이미지 안에 들어오는지"""
    z = np.where(c[..., 2] > 1e-6, c[..., 2], np.nan)
    u = CAM_W / 2.0 + CAM_FX * c[..., 0] / z
    v = CAM_H / 2.0 + CAM_FX * c[..., 1] / z
    return (c[..., 2] > 1e-6) & (u >= 0) & (u < CAM_W) & (v >= 0) & (v < CAM_H)


def runs(ok, s_cm):
    """True가 이어지는 구간 [(시작 cm, 끝 cm)]"""
    out, start = [], None
    for i, v in enumerate(list(ok) + [False]):
        if v and start is None:
            start = i
        if not v and start is not None:
            out.append((s_cm[start], s_cm[i - 1]))
            start = None
    return out


sweep = []
if args.z_sweep:
    if seam is None:
        raise SystemExit("[중단] --z-sweep은 용접선 좌표가 필요함 (weld_scene.py 또는 --seam)")
    base = np.array(args.base_xy)
    sh = base + np.array([SHOULDER_X, SHOULDER_Y])
    L = float(np.linalg.norm(seam[1][:2] - seam[0][:2]))
    s = np.arange(0.0, L + 1e-9, 0.01)
    xy = seam[0][None, :2] + (s / L)[:, None] * (seam[1][:2] - seam[0][:2])[None, :]
    rr = np.linalg.norm(xy - sh[None, :], axis=1)
    mid = (seam[0][:2] + seam[1][:2]) / 2.0
    dmid = mid - sh
    print(f"\n== 계산: 용접선 높이 비교. 몸 {np.round(base, 4).tolist()}에 고정, 어깨 축에서 용접선까지 {abs(dmid[0]) * 100:.1f}cm, 용접선 길이 {L * 100:.0f}cm ==")
    print(f"기울기 = 공구 축이 수직 아래에서 벗어난 각도. 카메라 = 팁이 용접선 중점에 닿은 자세들에서 카메라~중점 거리 (기준 {args.cam_min * 100:.0f}cm 이상, 화각 안)")
    print(f"{'높이(cm)':>8} | {'자유: 닿는 구간(cm) / 길이':<26} | {'고정: 닿는 구간 / 길이':<22} | {'중점 자세 수':>9} | {'기울기 범위(°)':>13} | {'카메라 거리 범위(cm)':>17} | {'15cm 이상 + 화각 안':>15} | 고른 자세 관절(°)")
    for z in args.z_sweep:
        cells = []
        for mode in ("자유", "고정"):
            iv = runs(reach(mode, rr, np.full(rr.shape, z)), s * 100)
            cells.append((", ".join(f"{a:.0f}~{b:.0f}" for a, b in iv) or "없음") + f" / {sum(b - a for a, b in iv):.0f}")
        # 팁이 중점에 닿는 격자 자세 (오차 4mm 이내)
        m = (np.abs(r_all - np.linalg.norm(dmid)) < 0.004) & (np.abs(z_all - z) < 0.004) & (r_all > 0)
        row = {"z": z, "q": None}
        if m.any():
            ii = np.argwhere(m)
            q = {"joint1": math.atan2(dmid[1], dmid[0]), "joint2": grids[0][ii[:, 0]], "joint3": grids[1][ii[:, 1]], "joint4": grids[2][ii[:, 2]]}
            p_cam, R_cam = fk_full(cam_chain, q)
            tgt = np.array([mid[0] - base[0], mid[1] - base[1], z - args.base_z])
            c = np.einsum("nji,nj->ni", R_cam, tgt[None, :] - p_cam)   # 카메라 프레임에서 본 중점
            dist = np.linalg.norm(c, axis=1)
            vis = in_image(c)
            good = vis & (dist >= args.cam_min)
            tilt = np.abs(t_all[m])
            k = int(np.where(good, dist, -1).argmax()) if good.any() else (int(np.where(vis, dist, -1).argmax()) if vis.any() else int(dist.argmax()))
            row["q"] = {"joint1": q["joint1"], "joint2": float(q["joint2"][k]), "joint3": float(q["joint3"][k]), "joint4": float(q["joint4"][k]), "joint5": 0.0}
            row.update({"calc_tilt": float(tilt[k]), "calc_dist": float(dist[k]), "calc_vis": bool(vis[k])})
            qdeg = np.round(np.degrees([row["q"][n] for n in ARM]), 1).tolist()
            print(f"{z * 100:>10.0f} | {cells[0]:<30} | {cells[1]:<24} | {int(m.sum()):>12} | {tilt.min():>6.0f}~{tilt.max():<8.0f} | {dist.min() * 100:>9.1f}~{dist.max() * 100:<9.1f} | "
                  f"{'있음 (' + str(int(good.sum())) + '개)' if good.any() else '없음':>18} | {qdeg} (기울기 {tilt[k]:.0f}°, 카메라 {dist[k] * 100:.1f}cm, 화각 {'안' if vis[k] else '밖'})")
        else:
            print(f"{z * 100:>10.0f} | {cells[0]:<30} | {cells[1]:<24} | {0:>12} | {'-':>15} | {'-':>20} | {'중점에 안 닿음':>18} |")
        sweep.append(row)
elif seam is not None:
    print_plan(seam[0], seam[1], f"용접선 ({seam_src})에 대한 몸 위치")
else:
    dists = [0.0, 0.05, 0.10, 0.15, 0.20, 0.25]
    print(f"\n== 계산: 용접선 좌표가 없어서(--seam 없음, weld_scene.py 없음) 수평 용접선을 가정 ==")
    print(f"몸을 한 번 세웠을 때 이어서 닿는 길이(cm) / 길이 {args.length * 100:.0f}cm를 덮는 데 필요한 몸 위치 수. 자유 | 고정")
    print(f"{'팁 높이(cm)':>10} | " + " | ".join(f"선에서 {d * 100:>2.0f}cm".center(21) for d in dists))
    for z in args.heights:
        cells = []
        for d in dists:
            c = []
            for mode in ("자유", "고정"):
                L = span(mode, z, d)
                c.append(f"{L * 100:>3.0f}/{math.ceil(args.length / L) if L > 0 else '-':<2}")
            cells.append(" | ".join(c).center(21))
        print(f"{z * 100:>12.0f} | " + " | ".join(cells))

if not args.sim:
    raise SystemExit(0)

# ---------------- 시뮬 확인 ----------------
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
ALL = np.ones(r_all.shape, dtype=bool)
FIXED = tilt_err <= args.tol


def far_pose(mask):
    m = mask & (np.abs(z_all - args.sim_z) < BIN) & (r_all > 0)
    if not m.any():
        return None
    i, j, k = np.unravel_index(np.where(m, r_all, -1.0).argmax(), r_all.shape)
    return {"joint1": 0.0, "joint2": float(grids[0][i]), "joint3": float(grids[1][j]), "joint4": float(grids[2][k]), "joint5": 0.0}


def pose_for(p_rel, mask):
    """루트 링크 기준 목표점에 팁이 가장 가까운 격자 자세. 반환: (관절 dict, 남는 오차 m)"""
    dx, dy = p_rel[0] - SHOULDER_X, p_rel[1] - SHOULDER_Y
    cost = np.where(mask & (r_all > 0), (r_all - math.hypot(dx, dy)) ** 2 + (z_all - args.base_z - p_rel[2]) ** 2, np.inf)
    i, j, k = np.unravel_index(cost.argmin(), cost.shape)
    return ({"joint1": math.atan2(dy, dx), "joint2": float(grids[0][i]), "joint3": float(grids[1][j]),
             "joint4": float(grids[2][k]), "joint5": 0.0}, float(math.sqrt(cost[i, j, k])))


from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import omni.usd
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

# 걷기 스크립트(rospider_wasd.py)와 같은 서보 게인. USD 드라이브 단위는 degree 기준
KP, KD, MAX_TORQUE, MAX_VEL_DEG = 1.0, 0.02, 2.0, 400.0
SPAWN_Z = 0.17
SETTLE_STEPS, RAMP_STEPS, HOLD_STEPS = 120, 360, 240   # 1초 안정 + 3초 램프 + 2초 유지
WITH_PLATE = seam is not None and seam_src == "weld_scene.py"


def run(q_goal=None, target=None, mask=None, seam_z=None, look_at=None):
    """q_goal(관절 dict)을 보내거나, target(world 점)에 팁이 닿는 자세를 골라서 보낸다.
    seam_z를 주면 판을 그 높이로 만들고, look_at(world 점)을 주면 손목 카메라에서 본 좌표도 잰다"""
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=1.0 / 60.0)
    stage = omni.usd.get_context().get_stage()
    world.scene.add_default_ground_plane(static_friction=1.0, dynamic_friction=1.0, restitution=0.0)
    if WITH_PLATE:
        import weld_scene

        if seam_z is not None:
            weld_scene.set_seam_z(seam_z)
        weld_scene.build_weld_scene(stage)
    add_reference_to_stage(os.path.abspath(args.usd), "/World/rospider")
    art_root, prims = None, {}
    for p in Usd.PrimRange(stage.GetPrimAtPath("/World/rospider")):
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            art_root = p.GetPath().pathString
        if p.GetName() in (root_link, "end_effector_link", "depth_cam_frame"):
            prims.setdefault(p.GetName(), p)
        if p.IsA(UsdPhysics.RevoluteJoint):
            for s in list(p.GetAppliedSchemas()):
                if s.startswith("PhysxMimicJointAPI:"):
                    p.RemoveAPI(PhysxSchema.PhysxMimicJointAPI, s.split(":", 1)[1])
            d = UsdPhysics.DriveAPI.Apply(p, "angular")
            d.CreateTypeAttr("force")
            d.CreateStiffnessAttr(KP)
            d.CreateDampingAttr(KD)
            d.CreateMaxForceAttr(MAX_TORQUE)
            d.CreateTargetPositionAttr(0.0)
            p.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(MAX_VEL_DEG)
    robot = world.scene.add(SingleArticulation(prim_path=art_root, name="rospider"))
    world.reset()
    robot.set_world_pose(position=np.array([0.0, 0.0, SPAWN_Z]))
    dof = list(robot.dof_names)
    idx = np.array([dof.index(n) for n in ARM])
    ctrl = robot.get_articulation_controller()

    def xf(name):
        return UsdGeom.XformCache().GetLocalToWorldTransform(prims[name])

    for _ in range(SETTLE_STEPS):
        ctrl.apply_action(ArticulationAction(joint_positions=np.zeros(len(ARM)), joint_indices=idx))
        world.step(render=False)
    ik_err = 0.0
    if q_goal is None:
        # 로봇이 내려앉은 실제 위치 기준으로 목표점을 루트 링크 좌표로 바꿔서 자세를 고른다
        p_rel = np.array(xf(root_link).GetInverse().Transform(Gf.Vec3d(*[float(v) for v in target])))
        q_goal, ik_err = pose_for(p_rel, mask)
    goal = np.array([q_goal[n] for n in ARM])
    for i in range(RAMP_STEPS + HOLD_STEPS):
        a = min(1.0, (i + 1) / RAMP_STEPS)
        ctrl.apply_action(ArticulationAction(joint_positions=a * goal, joint_indices=idx))
        world.step(render=False)
    Tb, Te = xf(root_link), xf("end_effector_link")
    up = Tb.TransformDir(Gf.Vec3d(0, 0, 1))
    tool = Te.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()
    res = {"goal": goal, "q": robot.get_joint_positions()[idx], "ik_err": ik_err,
           "ee_rel": np.array(Tb.GetInverse().Transform(Te.ExtractTranslation())),
           "tip": np.array(Te.Transform(Gf.Vec3d(*[float(v) for v in tip_offset]))),
           "base": np.array(Tb.ExtractTranslation()),
           "Tb": Tb,
           "body_tilt": math.degrees(math.acos(max(-1.0, min(1.0, up[2])))),
           "tool_from_down": math.degrees(math.acos(max(-1.0, min(1.0, -tool[2]))))}
    if look_at is not None and "depth_cam_frame" in prims:
        res["cam_c"] = np.array(xf("depth_cam_frame").GetInverse().Transform(Gf.Vec3d(*[float(v) for v in look_at])))
    world.clear_instance()
    omni.usd.get_context().new_stage()
    return res


print("\n== 시뮬: Isaac Sim 5.1 headless, 1초 안정 후 팔 목표를 3초 램프로 보내고 2초 유지 ==", flush=True)
print(f"USD: {args.usd}, 게인 KP {KP} / KD {KD} / MAX_TORQUE {MAX_TORQUE} (임시 값), 다리는 0도 유지, 로봇은 원점에서 +x를 봄", flush=True)
print(f"ㄴ자 판: {'있음 (weld_scene.py, 충돌 켜짐. 용접봉은 충돌 없음)' if WITH_PLATE else '없음'}", flush=True)

if sweep:
    print(f"SWEEP 위 표에서 고른 자세를 판이 있는 장면에 보냄 (팁 목표 = 용접선 중점)", flush=True)
    print(f"SWEEP {'높이(cm)':>8} | {'팁~중점(mm)':>10} | {'기울기(°)':>8} | {'카메라~중점(cm)':>13} | {'깊이 z(cm)':>9} | 화각 | {'관절 오차 최대(°)':>15} | 몸 기울기(°)", flush=True)
    for row in sweep:
        if row["q"] is None:
            print(f"SWEEP {row['z'] * 100:>10.0f} | 중점에 안 닿아서 안 돌림", flush=True)
            continue
        pt = np.array([(seam[0][0] + seam[1][0]) / 2.0, (seam[0][1] + seam[1][1]) / 2.0, row["z"]])
        r = run(q_goal=row["q"], seam_z=row["z"], look_at=pt)
        c = r.get("cam_c")
        print(f"SWEEP {row['z'] * 100:>10.0f} | {np.linalg.norm(r['tip'] - pt) * 1000:>12.1f} | {r['tool_from_down']:>10.1f} | "
              f"{np.linalg.norm(c) * 100:>16.1f} | {c[2] * 100:>11.1f} | {'안' if bool(in_image(c)) else '밖':>3} | "
              f"{np.abs(np.degrees(r['q'] - r['goal'])).max():>17.1f} | {r['body_tilt']:.1f}", flush=True)
        # 팁 오차를 원인별로 나눔 (mm)
        def at_body(q):   # 실제 몸 자세에서 FK로 구한 팁 (월드)
            return np.array(r["Tb"].Transform(Gf.Vec3d(*[float(v) for v in fk(chain, q, tip_offset)[0]])))
        nominal = np.array([args.base_xy[0], args.base_xy[1], args.base_z]) + fk(chain, row["q"], tip_offset)[0]   # 계산에서 가정한 몸 위치 (회전 없음)
        goal_tip, real_tip = at_body(row["q"]), at_body(dict(zip(ARM, r["q"])))
        yaw = math.degrees(math.atan2(r["Tb"].TransformDir(Gf.Vec3d(1, 0, 0))[1], r["Tb"].TransformDir(Gf.Vec3d(1, 0, 0))[0]))
        print(f"SWEEP   원인(mm): 격자 자세 선택 {np.linalg.norm(nominal - pt) * 1000:.1f} | 몸 위치/방향 가정 {np.linalg.norm(goal_tip - nominal) * 1000:.1f} "
              f"(실제 몸 x, y, z {np.round(r['base'], 4).tolist()}, yaw {yaw:.2f}°) | 관절 추종 {np.linalg.norm(real_tip - goal_tip) * 1000:.1f} | FK 모델 {np.linalg.norm(r['tip'] - real_tip) * 1000:.1f}", flush=True)
    app.close()
    raise SystemExit(0)

poses = [("capture_rgbd 자세", {"joint1": 0.0, "joint2": math.radians(-45), "joint3": math.radians(-45), "joint4": math.radians(-30), "joint5": 0.0})]
for label, mask in ((f"자유, 높이 {args.sim_z * 100:.0f}cm에서 가장 먼 자세", ALL), (f"고정, 높이 {args.sim_z * 100:.0f}cm에서 가장 먼 자세", FIXED)):
    q = far_pose(mask)
    if q is not None:
        poses.append((label, q))
for label, q_goal in poses:
    r = run(q_goal=q_goal)
    p_goal, _ = fk(chain, q_goal, [0, 0, 0])
    p_now, _ = fk(chain, dict(zip(ARM, r["q"])), [0, 0, 0])
    print(f"SIM [{label}]", flush=True)
    print(f"SIM   목표 관절(°): {np.round(np.degrees(r['goal']), 1).tolist()}", flush=True)
    print(f"SIM   실제 관절(°): {[round(float(v), 1) for v in np.degrees(r['q'])]}  (차이 최대 {np.abs(np.degrees(r['q'] - r['goal'])).max():.1f}°)", flush=True)
    print(f"SIM   end_effector_link (루트 기준, m): 시뮬 {np.round(r['ee_rel'], 4).tolist()} / 실제 관절로 FK {np.round(p_now, 4).tolist()} / 목표 관절로 FK {np.round(p_goal, 4).tolist()}", flush=True)
    print(f"SIM   FK와 시뮬 차이 {np.linalg.norm(r['ee_rel'] - p_now) * 1000:.1f}mm, 목표 위치와 시뮬 차이 {np.linalg.norm(r['ee_rel'] - p_goal) * 1000:.1f}mm", flush=True)
    print(f"SIM   몸 높이 {r['base'][2]:.4f}m, 몸 기울기 {r['body_tilt']:.1f}°", flush=True)

if seam is not None:
    L = float(np.linalg.norm(seam[1] - seam[0]))
    print(f"SEAM 용접선 위의 점에 팁을 보냄 (몸은 원점에 그대로). 격자 자세라 계산 오차가 몇 mm 남음", flush=True)
    print(f"SEAM {'자세':<4} {'점(cm)':>7} | {'계산 오차(mm)':>12} | {'시뮬: 팁~점 거리(mm)':>18} | {'관절 오차 최대(°)':>15} | {'공구 축, 수직 아래에서(°)':>20} | 몸 기울기(°) | 몸 x, y (m)", flush=True)
    for mode, mask in (("자유", ALL), ("고정", FIXED)):
        for s in np.arange(0.0, L + 1e-9, 0.10):
            pt = seam[0] + (seam[1] - seam[0]) * (s / L)
            r = run(target=pt, mask=mask)
            print(f"SEAM {mode:<4} {s * 100:>7.0f} | {r['ik_err'] * 1000:>14.1f} | {np.linalg.norm(r['tip'] - pt) * 1000:>20.1f} | "
                  f"{np.abs(np.degrees(r['q'] - r['goal'])).max():>17.1f} | {r['tool_from_down']:>24.1f} | {r['body_tilt']:>10.1f} | {r['base'][0]:.3f}, {r['base'][1]:.3f} | 관절(°) {np.round(np.degrees(r['goal']), 1).tolist()}", flush=True)
app.close()
