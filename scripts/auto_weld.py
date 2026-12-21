"""탐색 → 접근(걷기) → 재측정 → 용접을 한 번에 돌리는 스크립트 (Isaac Sim 5.1 standalone)

흐름:
  1. 탐색: poses.json의 '탐색' 자세에서 한 프레임. detect_seam()으로 용접선 픽셀을 찾고 depth로 양 끝점(월드)을 구함
  2. 접근: 용접선 중점 앞, 어깨~선 수평 거리 STANDOFF 자리까지 P제어로 걸어감. 도착하면 팔을 접근 자세(시작점 위 HOVER)로
     --track: 걷는 동안 팔을 세우지 않고 카메라가 용접선을 보게 두고, TRACK_EVERY_STEPS 걸음마다 멈춰서 다시 찾아 목표를 고침.
     못 찾거나 카메라~선이 TRACK_MIN_DIST 안쪽이면 마지막 좌표를 그대로 씀 (로그와 json의 "track"에 남음)
  3. 재측정: 접근 자세에서 한 번 더 찾음. depth가 안 나오면 1번 좌표를 그대로 씀
  4. 용접: IK로 용접봉 끝을 시작점 → 끝점으로 일정한 속도로 이동. 스텝마다 팁~실제 용접선 거리 기록

걷기 함수(leg_targets)와 걸음 값은 pose_teach.py(rospider_wasd.py 복사본)에서 가져온다.
용접 장면은 weld_scene.py, 깊이 좌표 변환은 verify_depth_seam.py와 같은 방식.
IK는 check_ik_reach.py의 격자 자세가 6mm쯤 어긋나서, 여러 시작 자세에서 수치 IK(감쇠 최소제곱)로 푼다. 기울기는 자유.
몸 위치와 방향은 시뮬 값을 그대로 쓴다 (실물에서는 오도메트리 오차가 더해진다).
--odom-noise: 제어가 쓰는 몸 위치/방향(body())에 걸음마다 랜덤 오차를 쌓는다(드리프트). 팁 오차와 도착 오차는 실제 값으로 잰다.

실행:
    source env_isaacsim51/bin/activate
    python scripts/auto_weld.py                                    # 창으로 보기
    OMNI_KIT_ACCEPT_EULA=YES python scripts/auto_weld.py --headless --seam-z 0.15 --start-dist 1.0 --save
    OMNI_KIT_ACCEPT_EULA=YES python scripts/auto_weld.py --headless --track --seed 0
    OMNI_KIT_ACCEPT_EULA=YES python scripts/auto_weld.py --headless --track --seed 0 --odom-noise mid
"""
import argparse
import csv
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pose_teach  # noqa: E402  (leg_targets, 걸음 값. rospider_wasd.py 복사본)
import weld_scene  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("usd", nargs="?", default=os.path.join(ROOT, "usd51", "rospider.usd"))
parser.add_argument("--urdf", default=os.path.join(ROOT, "rospider.urdf"))
parser.add_argument("--poses", default=os.path.join(ROOT, "out", "poses.json"))
parser.add_argument("--seam-z", type=float, default=0.15, help="용접선 높이(m)")
parser.add_argument("--start-dist", type=float, default=1.0, help="시작할 때 몸에서 용접선까지 수평 거리(m)")
parser.add_argument("--headless", action="store_true")
parser.add_argument("--gui", action="store_true", help="창으로 보기 (--headless를 안 주면 원래 창으로 뜸. 알아보기 쉽게 둔 옵션)")
parser.add_argument("--auto-close", action="store_true", help="창 모드에서 끝나면 바로 닫음")
parser.add_argument("--record", action="store_true", help="전체 화면 카메라를 mp4로 저장 (out/auto_weld/<이름>.mp4, 15fps). 창 없이도 됨")
parser.add_argument("--seed", type=int, help="시작 위치와 방향에 랜덤 오프셋을 줌 (같은 seed면 같은 오프셋)")
parser.add_argument("--rand-xy", type=float, default=0.05, help="--seed를 줬을 때 시작 위치 오프셋 범위 ±m")
parser.add_argument("--rand-yaw", type=float, default=5.0, help="--seed를 줬을 때 시작 방향 오프셋 범위 ±도")
parser.add_argument("--no-tilt-pref", action="store_true", help="IK에서 기울기를 55° 쪽으로 미는 것을 끔 (비교용)")
parser.add_argument("--track", action="store_true", help="걷는 동안 카메라로 용접선을 보면서 몇 걸음마다 다시 찾아 목표를 갱신")
parser.add_argument("--odom-noise", choices=["small", "mid", "large"], help="걸음마다 몸 위치/방향 추정에 랜덤 오차를 쌓음 (크기는 ODOM_NOISE). 랜덤은 --seed로 정함")
parser.add_argument("--save", action="store_true", help="단계별 손목 카메라 프레임과 전체 화면을 저장")
parser.add_argument("--out", default=os.path.join(ROOT, "out", "auto_weld"))
args = parser.parse_args()
USD = os.path.abspath(args.usd)
TAG = f"z{args.seam_z * 100:.0f}_d{args.start_dist * 100:.0f}" + (f"_s{args.seed}" if args.seed is not None else "") + ("_notilt" if args.no_tilt_pref else "") + ("_track" if args.track else "") + (f"_odom{args.odom_noise}" if args.odom_noise else "")
if args.gui and args.headless:
    parser.error("--gui와 --headless는 같이 못 씀")

# ---------------- 값 ----------------
STANDOFF = 0.305        # 접근: 어깨 축에서 용접선까지 수평 거리 (m). 앞다리가 바닥판에 안 올라가는 가장 가까운 자리
HOVER = 0.03            # 접근 자세: 팁을 시작점에서 이만큼 띄움 (m)
WELD_SPEED = 0.02       # 용접 속도 (m/s)
ARM_SPEED_DEG = 30.0    # 팔 자세를 바꿀 때 속도 (도/초)
POS_TOL = 0.004         # 걷기: 마지막 직진에서 남은 거리가 이보다 작으면 멈춤 (m)
PRE_DIST, PRE_TOL = 0.10, 0.02   # 걷기: 목표보다 이만큼 뒤 자리까지 먼저 감 (m), 그 자리 도착 판정 (m)
YAW_TOL = math.radians(1.0)
KV, KW = 4.0, 3.0       # P제어 게인 (거리 -> 전진, 각도 -> 회전). 출력은 -1~1로 자름
WALK_TIMEOUT = 120.0    # s
IK_TOL = 0.001          # IK 수렴 판정 (m)
TILT_PREF_DEG = 55.0    # 용접봉 기울기(수직 아래에서 벗어난 각도)를 될 수 있으면 이 근처로. 눕힐수록 그리퍼가 바닥판에 닿음
PITCH_PREF = -math.radians(180.0 - TILT_PREF_DEG)   # joint2+3+4 합 (음수가 앞으로 숙임)
SUCCESS_MAX_MM = 5.0    # 성공 기준: 팁 최대 오차
SUCCESS_COVER = 0.99    # 성공 기준: 실제 용접선 길이 중 용접한 비율 (탐색에서 찾은 길이가 아니라 실제 선 기준)
# --track
TRACK_EVERY_STEPS = 4   # 이만큼 걸을 때마다 다시 찾음 (한 걸음 = 걸음 주기의 절반)
TRACK_MIN_DIST = 0.5    # 카메라~용접선이 이보다 가까우면 다시 찾지 않고 마지막 좌표를 씀 (m)
TRACK_SETTLE = 0.3      # 다시 찾기 전에 멈춰서 기다리는 시간 (s)
TRACK_TIP_CLEAR = 0.05  # 걷는 동안 용접봉 끝을 용접선 높이보다 이만큼은 위에 둠 (m). 가까이서 숙이면 바닥판에 닿음
# --odom-noise: 한 걸음(걸음 주기의 절반)마다 몸 기준으로 더하는 오차의 표준편차 (앞뒤·옆 m, 방향 도). 정규분포, 평균 0
ODOM_NOISE = {"small": (0.002, 0.2), "mid": (0.005, 0.5), "large": (0.010, 1.0)}

# 손목 카메라: Aurora930 Pro 사양표 기준 (capture_rgbd.py와 같은 값)
CAM_W, CAM_H = 640, 400
CAM_HFOV_DEG = 74.0
CAM_H_APERTURE = 20.955
DEPTH_MIN, DEPTH_MAX = 0.15, 3.00
FX = (CAM_W / 2.0) / math.tan(math.radians(CAM_HFOV_DEG / 2.0))
CX, CY = CAM_W / 2.0, CAM_H / 2.0
RED_DIFF = 60
END_GAP_PX = 8          # 양 끝 찾기: 빨강이 이만큼(픽셀) 끊겨도 이어서 본다. 멀리서는 선이 1~2픽셀이라 군데군데 흐려짐

# 걷기 스크립트(rospider_wasd.py)와 같은 서보 게인. USD 드라이브 단위는 degree 기준
KP, KD, MAX_TORQUE, MAX_VEL_DEG = 1.0, 0.02, 2.0, 400.0
SPAWN_Z = 0.17
ARM = ["joint1", "joint2", "joint3", "joint4"]
LEGS = pose_teach.LEGS
LEG_NAMES = [f"{seg}_{leg}_joint" for leg in LEGS for seg in ("coxa", "femur", "tibla")]
SEARCH_POSE_DEG = [0.0, 0.0, -100.0, 0.0]   # poses.json에 '탐색'이 없을 때
WALK_POSE_DEG = [0.0, 0.0, 0.0, 0.0]        # 걸을 때 팔 자세 (수직으로 세움. 뻗은 채 다가가면 벽에 부딪힘)
TRACK_J23_DEG = (45.0, -115.0)              # --track: 걸을 때 joint2, joint3. 어깨를 뒤로 젖혀서 팔 끝이 덜 나오게. joint1, joint4는 선을 겨눔
IK_SEEDS_DEG = [[0, -60, -60, -30], [0, -90, -45, 0], [0, -30, -100, 20], [0, -110, -10, -10], [0, -45, -90, 45], [0, -100, -60, 30]]

pose_src = "SEARCH_POSE_DEG"
if os.path.isfile(args.poses):
    for p in json.load(open(args.poses, encoding="utf-8")).get("poses", []):
        if p.get("name") == "탐색":
            tgt = p.get("joint_target_deg") or p
            SEARCH_POSE_DEG = [float(tgt[n]) for n in ARM]
            pose_src = os.path.relpath(args.poses, ROOT)


# ---------------- 용접선 찾기 (나중에 바꿀 부분) ----------------
def detect_seam(rgb, depth):
    """용접선 픽셀을 찾는다. 반환: (us, vs) 픽셀 좌표 배열.
    지금은 색으로 찾는다: 빨강(R이 G, B보다 RED_DIFF 이상 큼)이고 G와 B가 비슷한 픽셀 (주황색 용접봉 끝은 빼려고).
    depth는 지금은 안 쓰지만, 형상으로 찾는 방법으로 바꿀 때 쓰라고 받아 둔다."""
    r, g, b = (rgb[:, :, i].astype(int) for i in range(3))
    vs, us = np.nonzero((r - g > RED_DIFF) & (r - b > RED_DIFF) & (np.abs(g - b) < 40))
    return us, vs


def seam_ends_px(rgb, us, vs):
    """detect_seam이 찾은 픽셀에 화면 직선을 맞추고, 그 직선을 따라 빨강 양을 더해 양 끝을 다시 구한다.
    멀리서는 선이 1~2픽셀이라 일부가 흐려져 RED_DIFF를 못 넘는다. 그래서 (1) 직선 옆 몇 픽셀의 빨강을 더한 값으로 보고
    (2) END_GAP_PX까지 끊긴 구간은 잇고 (3) 끝 픽셀이 덮인 비율로 픽셀보다 잘게 끝을 정한다.
    반환: [((u, v), 끝이 화면 안에 있는지), ...] 두 개. 연속 픽셀 좌표(픽셀 k는 k~k+1). 못 구하면 None"""
    if len(us) < 5:
        return None
    red = np.clip(rgb[:, :, 0].astype(float) - np.maximum(rgb[:, :, 1], rgb[:, :, 2]), 0.0, None)
    swap = np.ptp(vs) > np.ptp(us)   # 화면에서 세로에 가까운 선이면 축을 바꿔서 같은 식으로
    a, b = (vs, us) if swap else (us, vs)
    if swap:
        red = red.T
    keep = np.ones(len(a), dtype=bool)
    for _ in range(2):
        k, c = np.polyfit(a[keep], b[keep], 1)
        res = np.abs(b - (k * a + c))
        keep = res < 3.0
        if keep.sum() < 5:
            return None
    w = int(math.ceil(res[keep].max())) + 3
    B, A = red.shape
    mass = np.zeros(A)
    for i in range(A):
        bc = int(round(k * i + c))
        mass[i] = red[max(0, bc - w):max(0, min(B, bc + w + 1)), i].sum()
    lo, hi = int(a[keep].min()), int(a[keep].max())
    inner = mass[lo + 2:hi - 1] if hi - lo > 6 else mass[lo:hi + 1]
    ref = float(np.median(inner))
    if ref <= 0.0:
        return None
    f = np.clip(mass / ref, 0.0, 1.0)

    def walk(start, step):
        kk, gap, i = start, 0, start + step
        while 0 <= i < A and gap < END_GAP_PX:
            if f[i] >= 0.5:
                kk, gap = i, 0
            else:
                gap += 1
            i += step
        nxt = f[kk + step] if 0 <= kk + step < A else 0.0
        return (kk + f[kk] + nxt) if step > 0 else (kk + 1 - f[kk] - nxt)

    ends = []
    for ae in (walk(lo, -1), walk(hi, 1)):
        be = k * (ae - 0.5) + c + 0.5
        ends.append(((be, ae) if swap else (ae, be), bool(4.0 <= ae <= A - 4.0)))   # 화면 가장자리에서 끊긴 것은 진짜 끝이 아님
    return ends


# ---------------- URDF FK / IK ----------------
def rpy_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_mat(axis, q):
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1.0 - math.cos(q)) * (K @ K)


def load_chain(path, tip):
    root = ET.parse(path).getroot()
    by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
    chain, link = [], tip
    while link in by_child:
        j = by_child[link]
        o = j.find("origin")
        xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
        rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
        ax = j.find("axis")
        lim = j.find("limit")
        chain.append((j.get("name"), j.get("type"), np.array(xyz), rpy_mat(*rpy),
                      [float(v) for v in ax.get("xyz").split()] if ax is not None else None,
                      (float(lim.get("lower")), float(lim.get("upper"))) if lim is not None else None))
        link = j.find("parent").get("link")
    return link, chain[::-1]


def fk(chain, q):
    """q: 팔 관절 4개(rad). 반환: (끝 링크 위치, 회전, joint4 원점 높이), 루트 링크 기준"""
    qd = dict(zip(ARM, q))
    R, p, wrist_z = np.eye(3), np.zeros(3), 0.0
    for name, typ, xyz, Rrpy, axis, _ in chain:
        p = p + R @ xyz
        if name == "joint4":
            wrist_z = p[2]
        R = R @ Rrpy
        if typ != "fixed":
            R = R @ axis_mat(axis, qd.get(name, 0.0))
    return p, R, wrist_z


root_link, tip_chain = load_chain(args.urdf, "end_effector_link")
_, cam_chain = load_chain(args.urdf, "depth_cam_frame")   # 광학 프레임: +Z 전방, +X 오른쪽, +Y 아래
TIP_OFFSET = np.array(weld_scene.WELD_TIP_OFFSET, dtype=float)
LIMITS = {n: lim for n, t, _, _, _, lim in tip_chain if t != "fixed"}
Q_LO = np.array([LIMITS[n][0] for n in ARM])
Q_HI = np.array([LIMITS[n][1] for n in ARM])
SHOULDER_X = float(next(c for c in tip_chain if c[0] == "joint1")[2][0] + sum(c[2][0] for c in tip_chain[:[c[0] for c in tip_chain].index("joint1")]))


def tip_fk(q):
    p, R, _ = fk(tip_chain, q)
    return p + R @ TIP_OFFSET


def ik(target, q0, iters=40):
    """팁을 target(몸 기준)으로 보내는 관절 4개. 위치만 맞춤(기울기 자유). 반환: (q, 남은 오차 m)"""
    q = np.array(q0, dtype=float)
    for _ in range(iters):
        e = target - tip_fk(q)
        if np.linalg.norm(e) < 1e-5:
            break
        J = np.zeros((3, 4))
        for k in range(4):
            dq = np.zeros(4)
            dq[k] = 1e-5
            J[:, k] = (tip_fk(q + dq) - tip_fk(q - dq)) / 2e-5
        Jp = J.T @ np.linalg.inv(J @ J.T + 1e-4 * np.eye(3))
        step = Jp @ e
        # 위치에 영향이 없는 방향(남는 자유도 1개)으로만 기울기를 TILT_PREF 쪽으로 민다. 기울기를 제한하는 건 아님
        g = np.array([0.0, 1.0, 1.0, 1.0]) * (PITCH_PREF - (q[1] + q[2] + q[3]))
        if not args.no_tilt_pref:
            step = step + (np.eye(4) - Jp @ J) @ (0.3 * g)
        m = np.abs(step).max()
        if m > 0.2:
            step *= 0.2 / m
        q = np.clip(q + step, Q_LO, Q_HI)
    return q, float(np.linalg.norm(target - tip_fk(q)))


def ik_fresh(target):
    """여러 시작 자세에서 풀어서, 수렴한 것 중 손목(joint4)이 가장 높은 자세를 고른다 (판에 덜 부딪히게)"""
    yaw = math.atan2(target[1], target[0] - SHOULDER_X)
    best = None
    for seed in IK_SEEDS_DEG:
        q0 = np.radians(seed)
        q0[0] = yaw
        q, err = ik(target, q0)
        if err < IK_TOL:
            wz = fk(tip_chain, q)[2]
            if best is None or wz > best[2]:
                best = (q, err, wz)
    return (best[0], best[1]) if best else (None, None)


def look_arm(target):
    """--track: 카메라가 target(몸 기준)을 보는 팔 자세(rad). joint2, 3은 TRACK_J23_DEG로 두고 joint1(좌우), joint4(위아래)로 겨눈다"""
    j2, j3 = math.radians(TRACK_J23_DEG[0]), math.radians(TRACK_J23_DEG[1])
    d = SHOULDER_X + math.hypot(target[0] - SHOULDER_X, target[1])   # joint1을 0으로 놓고 본 앞쪽 거리
    j4 = 0.0
    for _ in range(4):
        pc, Rc, _ = fk(cam_chain, [0.0, j2, j3, j4])
        want = math.atan2(pc[2] - target[2], d - pc[0])              # 아래로 숙여야 하는 각
        j4 = float(np.clip(j4 - (want - math.atan2(-Rc[2, 2], Rc[0, 2])), Q_LO[3], Q_HI[3]))
    while j4 < 0.0 and tip_fk([0.0, j2, j3, j4])[2] < target[2] + TRACK_TIP_CLEAR:   # 용접봉 끝이 너무 내려가면 덜 숙임
        j4 += math.radians(2.0)
    return np.array([math.atan2(target[1], target[0] - SHOULDER_X), j2, j3, j4])


def quat_mat(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def fit_line(pw):
    """점들에 직선을 맞추고(1cm 넘게 벗어난 점은 빼고 다시), 직선 위의 양 끝점을 돌려준다"""
    keep = np.ones(len(pw), dtype=bool)
    for _ in range(3):
        c = pw[keep].mean(axis=0)
        d = np.linalg.svd(pw[keep] - c[None, :])[2][0]
        t = (pw - c[None, :]) @ d
        perp = np.linalg.norm(pw - (c[None, :] + t[:, None] * d[None, :]), axis=1)
        keep = perp < 0.01
        if keep.sum() < 5:
            return None
    return c + t[keep].min() * d, c + t[keep].max() * d, int(keep.sum())


from isaacsim import SimulationApp

app = SimulationApp({"headless": args.headless, "width": 1600, "height": 900})

import omni.usd
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.sensors.camera import Camera
from PIL import Image
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

# ---------------- 장면 ----------------
weld_scene.set_seam_z(args.seam_z)
TRUE_A, TRUE_B = np.array(weld_scene.SEAM_START, dtype=float), np.array(weld_scene.SEAM_END, dtype=float)   # 오차 기록용. 제어에는 안 씀
world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=1.0 / 60.0)
stage = omni.usd.get_context().get_stage()
world.scene.add_default_ground_plane(static_friction=1.0, dynamic_friction=1.0, restitution=0.0)
UsdLux.DomeLight.Define(stage, "/World/Dome").CreateIntensityAttr(1000.0)
weld_scene.build_weld_scene(stage)
add_reference_to_stage(USD, "/World/rospider")
art_root = frame = ee = None
for p in Usd.PrimRange(stage.GetPrimAtPath("/World/rospider")):
    if p.HasAPI(UsdPhysics.ArticulationRootAPI):
        art_root = p.GetPath().pathString
    if p.GetName() == "depth_cam_frame" and frame is None:
        frame = p
    if p.GetName() == "end_effector_link" and ee is None:
        ee = p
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
_, TIP_PATH = weld_scene.attach_weld_stick(stage, ee)
CAM_PATH = frame.GetPath().AppendChild("depth_camera").pathString
cam_prim = UsdGeom.Camera.Define(stage, CAM_PATH)
UsdGeom.Xformable(cam_prim).AddRotateXOp().Set(180.0)   # 광학 프레임(+Z 전방) -> USD 카메라(-Z 전방)
cam_prim.CreateHorizontalApertureAttr(CAM_H_APERTURE)
cam_prim.CreateVerticalApertureAttr(CAM_H_APERTURE * CAM_H / CAM_W)
cam_prim.CreateFocalLengthAttr((CAM_H_APERTURE / 2.0) / math.tan(math.radians(CAM_HFOV_DEG / 2.0)))
cam_prim.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))

# ---------------- 접촉 기록: 로봇 링크가 ㄴ자 판(/World/WeldJoint)에 닿으면 단계별로 센다 (충돌 설정은 안 바꿈) ----------------
LEG_TAGS = ("_LF", "_LM", "_LR", "_RF", "_RM", "_RR")
contacts = {}        # {단계: {링크 이름: 닿은 횟수}}
stage_now = ["0 시작"]
for p in Usd.PrimRange(stage.GetPrimAtPath("/World/rospider")):
    if p.HasAPI(UsdPhysics.RigidBodyAPI):
        PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr(0.0)


def on_contact(headers, data):
    for h in headers:
        a, b = str(PhysicsSchemaTools.intToSdfPath(h.actor0)), str(PhysicsSchemaTools.intToSdfPath(h.actor1))
        c0, c1 = str(PhysicsSchemaTools.intToSdfPath(h.collider0)), str(PhysicsSchemaTools.intToSdfPath(h.collider1))
        for mine, other in ((a, c1), (b, c0)):
            if mine.startswith("/World/rospider") and other.startswith("/World/WeldJoint"):
                d = contacts.setdefault(stage_now[0], {})
                key = mine.split("/")[-1] + "→" + other.split("/")[-1]
                d[key] = d.get(key, 0) + 1


from omni.physx import get_physx_simulation_interface
from pxr import PhysicsSchemaTools

contact_sub = get_physx_simulation_interface().subscribe_contact_report_events(on_contact)

robot = world.scene.add(SingleArticulation(prim_path=art_root, name="rospider"))
cam = Camera(prim_path=CAM_PATH, resolution=(CAM_W, CAM_H))
overview = Camera(prim_path="/World/overview_cam", resolution=(960, 600)) if (args.save or args.record) else None
world.reset()
start_xy, start_yaw = np.array([TRUE_A[0] - args.start_dist, 0.0]), 0.0
if args.seed is not None:
    rng = np.random.default_rng(args.seed)
    start_xy = start_xy + rng.uniform(-args.rand_xy, args.rand_xy, size=2)
    start_yaw = math.radians(float(rng.uniform(-args.rand_yaw, args.rand_yaw)))
robot.set_world_pose(position=np.array([start_xy[0], start_xy[1], SPAWN_Z]),
                     orientation=np.array([math.cos(start_yaw / 2.0), 0.0, 0.0, math.sin(start_yaw / 2.0)]))
cam.initialize()
cam.add_distance_to_image_plane_to_frame()
if overview is not None:
    overview.initialize()
    if args.record:   # 걷는 것까지 보이게 멀리서
        set_camera_view(eye=np.array([TRUE_A[0] - 1.0, -1.5, 0.9]), target=np.array([TRUE_A[0] - 0.35, 0.0, 0.1]), camera_prim_path="/World/overview_cam")
    else:
        set_camera_view(eye=np.array([TRUE_A[0] - 0.75, -0.95, 0.65]), target=np.array([TRUE_A[0] - 0.1, 0.0, args.seam_z]), camera_prim_path="/World/overview_cam")
video = None
if args.record:
    import cv2

    os.makedirs(args.out, exist_ok=True)
    video = cv2.VideoWriter(os.path.join(args.out, f"{TAG}.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 15.0, (960, 600))
if not args.headless:
    set_camera_view(eye=np.array([TRUE_A[0] - 1.3, -1.3, 0.9]), target=np.array([TRUE_A[0] - 0.3, 0.0, 0.1]))

dof = list(robot.dof_names)
leg_idx = np.array([dof.index(n) for n in LEG_NAMES])
arm_idx = np.array([dof.index(n) for n in ARM])
hold_idx = np.array([dof.index("joint5")])
ctrl = robot.get_articulation_controller()

# ---------------- 한 틱(1/60초) ----------------
state = {"t": 0.0, "phase": 0.0, "q_leg": np.zeros(len(LEG_NAMES)), "arm": np.zeros(4), "n": 0}
DT = 1.0 / 60.0


def tick(vx=0.0, wz=0.0, render=False):
    """걸음(vx, wz)과 팔 명령(state['arm'], rad)을 보내고 1/60초 진행"""
    if abs(vx) + abs(wz) > 0:
        half = int(state["phase"] * 2)
        state["phase"] = (state["phase"] + pose_teach.GAIT_HZ * DT) % 1.0
        if args.odom_noise and int(state["phase"] * 2) != half:
            odom_step()
    tg = pose_teach.leg_targets(state["phase"], vx, wz)
    des = np.array([tg[l][k] for l in LEGS for k in range(3)])
    state["q_leg"] += pose_teach.SMOOTH * (des - state["q_leg"])
    ctrl.apply_action(ArticulationAction(joint_positions=state["q_leg"], joint_indices=leg_idx))
    ctrl.apply_action(ArticulationAction(joint_positions=state["arm"], joint_indices=arm_idx))
    ctrl.apply_action(ArticulationAction(joint_positions=np.zeros(1), joint_indices=hold_idx))
    state["n"] += 1
    grab = video is not None and state["n"] % 4 == 0   # 60Hz 중 4번에 한 번 = 15fps
    if render or grab or not args.headless:
        world.step(render=True)
        if grab:
            fr = overview.get_rgba()
            if fr is not None and fr.size:
                video.write(cv2.cvtColor(fr[:, :, :3], cv2.COLOR_RGB2BGR))
    else:
        world.step(render=False)   # 물리 1/120초씩 두 번
        world.step(render=False)
    state["t"] += DT
    if not app.is_running():
        raise SystemExit(0)


def body_true():
    """몸(루트 링크) 실제 위치, 회전 행렬, yaw (시뮬 값)"""
    pos, quat = robot.get_world_pose()
    R = quat_mat(*[float(v) for v in quat])
    return np.array(pos, dtype=float), R, math.atan2(R[1, 0], R[0, 0])


def se2(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]])


# --odom-noise: 추정 = ODOM_D ∘ 실제 (평면 변환). 걸음마다 추정 자세 뒤에 몸 기준 오차를 붙인다: 추정 ← 추정 ∘ N
ODOM_D = np.eye(3)
odom_rng = np.random.default_rng([args.seed if args.seed is not None else 0, 1])   # 시작 오프셋과 다른 줄기 (같은 seed면 같은 오차 순서)
odom_info = {"steps": 0}


def odom_step():
    global ODOM_D
    sxy, syaw = ODOM_NOISE[args.odom_noise]
    pos, _, yaw = body_true()
    T = se2(pos[0], pos[1], yaw)
    dx, dy = odom_rng.normal(0.0, sxy, size=2)
    N = se2(float(dx), float(dy), math.radians(float(odom_rng.normal(0.0, syaw))))
    ODOM_D = ODOM_D @ T @ N @ np.linalg.inv(T)
    odom_info["steps"] += 1


def body():
    """몸(루트 링크) 위치, 회전 행렬, yaw. 제어는 이것만 쓴다. --odom-noise면 드리프트가 쌓인 추정값"""
    pos, R, yaw = body_true()
    if not args.odom_noise:
        return pos, R, yaw
    th = math.atan2(ODOM_D[1, 0], ODOM_D[0, 0])
    Rz = np.array([[math.cos(th), -math.sin(th), 0.0], [math.sin(th), math.cos(th), 0.0], [0.0, 0.0, 1.0]])
    xy = ODOM_D[:2, :2] @ pos[:2] + ODOM_D[:2, 2]
    R = Rz @ R
    return np.array([xy[0], xy[1], pos[2]]), R, math.atan2(R[1, 0], R[0, 0])


def odom_err():
    """추정 - 실제: 위치 오차(mm), 방향 오차(도)"""
    pe, _, ye = body()
    pt, _, yt = body_true()
    return float(np.linalg.norm(pe[:2] - pt[:2]) * 1000.0), math.degrees(wrap(ye - yt))


def arm_now():
    return np.array(robot.get_joint_positions()[arm_idx], dtype=float)


def tip_true():
    return np.array(UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(TIP_PATH)).ExtractTranslation())


def move_arm(q_goal, hold=1.0):
    """팔을 q_goal(rad)로 ARM_SPEED_DEG 속도로 보내고 hold초 기다림"""
    q_goal = np.array(q_goal, dtype=float)
    while np.abs(q_goal - state["arm"]).max() > 1e-6:
        state["arm"] = state["arm"] + np.clip(q_goal - state["arm"], -math.radians(ARM_SPEED_DEG) * DT, math.radians(ARM_SPEED_DEG) * DT)
        tick()
    for _ in range(int(hold / DT)):
        tick()


def save_frame(name, rgb=None):
    if not args.save:
        return
    os.makedirs(os.path.join(args.out, TAG), exist_ok=True)
    if rgb is not None:
        Image.fromarray(rgb).save(os.path.join(args.out, TAG, f"{name}_wrist.png"))
    for _ in range(3):
        tick(render=True)
    Image.fromarray(overview.get_rgba()[:, :, :3]).save(os.path.join(args.out, TAG, f"{name}_overview.png"))


def measure_seam(name):
    """한 프레임 찍어서 용접선 양 끝점(월드)을 구한다. 반환: dict 또는 None"""
    for _ in range(8):
        tick(render=True)
    rgb = cam.get_rgba()[:, :, :3].copy()
    depth = np.array(cam.get_depth(), dtype=np.float64)
    us, vs = detect_seam(rgb, depth)
    info = {"pixels": int(len(us)), "valid": 0}
    if args.save:
        vis = rgb.copy()
        vis[vs, us] = (0, 255, 0)
        os.makedirs(os.path.join(args.out, TAG), exist_ok=True)
        Image.fromarray(rgb).save(os.path.join(args.out, TAG, f"{name}_wrist_raw.png"))   # 표시 안 한 원본 (검출을 따로 확인할 때)
        np.save(os.path.join(args.out, TAG, f"{name}_depth.npy"), depth.astype(np.float32))
        save_frame(name, vis)
    if len(us) == 0:
        return None, info
    z = depth[vs, us]
    ok = np.isfinite(z) & (z >= DEPTH_MIN) & (z <= DEPTH_MAX)
    info["valid"] = int(ok.sum())
    info["too_close"] = int((np.isfinite(z) & (z < DEPTH_MIN)).sum())
    if ok.sum() < 20:
        return None, info
    ends_px = seam_ends_px(rgb, us, vs)
    us, vs, z = us[ok], vs[ok], z[ok]
    # 픽셀 + depth -> 카메라 -> 몸(팔 관절 각도로 FK) -> 월드(몸 위치)
    pc = np.stack([(us + 0.5 - CX) * z / FX, (vs + 0.5 - CY) * z / FX, z], axis=1)
    p_cam, R_cam, _ = fk(cam_chain, arm_now())
    pos, R, _ = body()
    pw = pos[None, :] + (p_cam[None, :] + pc @ R_cam.T) @ R.T
    fit = fit_line(pw)
    if fit is None:
        return None, info
    p0, p1 = fit[0], fit[1]
    info["ext_mm"], info["in0"], info["in1"] = [0.0, 0.0], False, False
    if ends_px is not None:
        # 화면에서 다시 구한 양 끝(픽셀)을 지나는 광선이 위에서 맞춘 3D 직선과 가장 가까운 점을 끝점으로 쓴다
        d = (p1 - p0) / np.linalg.norm(p1 - p0)
        o = pos + R @ p_cam
        new = []
        for (u_e, v_e), _ in ends_px:
            e = R @ (R_cam @ np.array([(u_e - CX) / FX, (v_e - CY) / FX, 1.0]))
            wv = p0 - o
            den = (d @ d) * (e @ e) - (d @ e) ** 2
            new.append(p0 + ((d @ e) * (e @ wv) - (e @ e) * (d @ wv)) / den * d if den > 1e-9 else None)
        if new[0] is not None and new[1] is not None:
            inside = [ends_px[0][1], ends_px[1][1]]
            if (new[1] - new[0]) @ d < 0:
                new, inside = new[::-1], inside[::-1]
            info["in0"], info["in1"] = inside
            info["ext_mm"] = [float((p0 - new[0]) @ d * 1000.0), float((new[1] - p1) @ d * 1000.0)]   # 양 끝을 얼마나 늘렸나 (+가 바깥쪽)
            p0, p1 = new
    info.update({"p0": p0, "p1": p1, "used": fit[2], "cam_dist": float(z.mean())})
    return info, info


def seam_err_mm(p):
    """점에서 실제 용접선(직선)까지 거리(mm)와, 선을 따라 잰 위치(cm)"""
    u = (TRUE_B - TRUE_A) / np.linalg.norm(TRUE_B - TRUE_A)
    t = float((p - TRUE_A) @ u)
    return float(np.linalg.norm(p - (TRUE_A + t * u)) * 1000.0), t * 100.0


rows = []   # (단계, 성공 여부, 내용, 걸린 시간 s)


def finish():
    weld = next((r for r in rows if r[0] == "4 용접"), None)
    ok_all = len(rows) == 4 and all(r[1] for r in rows)
    print(f"\nAUTO 결과: 용접선 높이 {args.seam_z * 100:.0f}cm, 시작 거리 {args.start_dist}m, 탐색 자세 {SEARCH_POSE_DEG} ({pose_src})", flush=True)
    print(f"AUTO {'단계':<8} | {'결과':<4} | {'시간(s)':>7} | 내용", flush=True)
    for name, ok, text, dt in rows:
        print(f"AUTO {name:<8} | {'성공' if ok else '실패':<4} | {dt:>8.1f} | {text}", flush=True)
    print(f"AUTO 전체: {'성공' if ok_all else '실패'} (기준: 실제 용접선의 {SUCCESS_COVER * 100:.0f}% 이상 용접하고 팁 최대 오차 {SUCCESS_MAX_MM:.0f}mm 이하), 총 {state['t']:.1f}s (시뮬 시간)", flush=True)
    os.makedirs(args.out, exist_ok=True)
    if video is not None:
        video.release()
        print(f"AUTO 영상: {os.path.join(args.out, TAG + '.mp4')}", flush=True)
    leg_hits = {st: {k: v for k, v in d.items() if k.split("→")[0].endswith(LEG_TAGS)} for st, d in contacts.items()}
    arm_hits = {st: {k: v for k, v in d.items() if not k.split("→")[0].endswith(LEG_TAGS)} for st, d in contacts.items()}
    result["contacts"] = {"legs": {k: v for k, v in leg_hits.items() if v}, "arm": {k: v for k, v in arm_hits.items() if v}}
    result["start"] = {"xy": [float(v) for v in start_xy], "yaw_deg": math.degrees(start_yaw), "seed": args.seed}
    print("AUTO 판에 닿은 링크(단계별 횟수) 다리:", json.dumps(result["contacts"]["legs"], ensure_ascii=False) or "없음", "/ 팔·그리퍼:", json.dumps(result["contacts"]["arm"], ensure_ascii=False), flush=True)
    json.dump({"seam_z": args.seam_z, "start_dist": args.start_dist, "success": ok_all, "sim_time_s": round(state["t"], 2),
               "stages": [{"stage": r[0], "success": bool(r[1]), "detail": r[2], "time_s": round(r[3], 2)} for r in rows], **result},
              open(os.path.join(args.out, f"{TAG}.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    print(f"AUTO 저장: {os.path.join(args.out, TAG + '.json')}" + (f", {TAG}_weld.csv" if weld else ""), flush=True)
    if not args.headless and not args.auto_close:
        print("창을 닫으면 종료", flush=True)
        while app.is_running():
            tick()
    app.close()
    raise SystemExit(0)


result = {}
for _ in range(60):   # 내려앉을 때까지 1초
    tick()

# ---------------- 1. 탐색 ----------------
stage_now[0] = "1 탐색"
t0 = state["t"]
move_arm(np.radians(SEARCH_POSE_DEG))
m1, info = measure_seam("1_search")
if m1 is None:
    rows.append(("1 탐색", False, f"용접선을 못 찾음 (빨간 픽셀 {info['pixels']}개, depth 유효 {info['valid']}개)", state["t"] - t0))
    finish()
P0, P1 = m1["p0"], m1["p1"]
if P0[1] > P1[1]:   # 시작점은 y가 작은 쪽으로 정함
    P0, P1 = P1, P0
e0, e1 = min(np.linalg.norm(P0 - TRUE_A), np.linalg.norm(P0 - TRUE_B)), min(np.linalg.norm(P1 - TRUE_A), np.linalg.norm(P1 - TRUE_B))
rows.append(("1 탐색", True, f"픽셀 {m1['used']}개, 카메라~선 {m1['cam_dist']:.2f}m, 찾은 길이 {np.linalg.norm(P1 - P0) * 100:.1f}cm (끝 보정 {m1['ext_mm'][0]:+.1f} / {m1['ext_mm'][1]:+.1f}mm), 양 끝점 오차 {e0 * 1000:.1f} / {e1 * 1000:.1f}mm", state["t"] - t0))
result["search"] = {"p0": P0.tolist(), "p1": P1.tolist(), "end_err_mm": [e0 * 1000, e1 * 1000], "ext_mm": m1["ext_mm"], "length_cm": float(np.linalg.norm(P1 - P0) * 100)}
print("AUTO 1 탐색 끝:", rows[-1][2], flush=True)

# ---------------- 2. 접근 ----------------
stage_now[0] = "2 접근(걷기)"
t0 = state["t"]


def set_goal():
    """지금 용접선 좌표(P0, P1)로 걸어갈 자리를 정한다"""
    global mid, n, goal_xy, goal_yaw, head_dir, pre_xy
    pos, _, _ = body()
    mid = (P0 + P1) / 2.0
    u = (P1 - P0)[:2] / np.linalg.norm((P1 - P0)[:2])
    n = np.array([-u[1], u[0]])
    if (pos[:2] - mid[:2]) @ n < 0:   # 로봇이 있는 쪽
        n = -n
    goal_xy = mid[:2] + n * (STANDOFF + SHOULDER_X)   # 몸이 용접선을 정면으로 볼 때 base_footprint 자리
    goal_yaw = math.atan2(-n[1], -n[0])
    head_dir = -n   # 용접선을 보는 방향
    pre_xy = goal_xy + n * PRE_DIST


def look_now():
    pos, R, _ = body()
    return look_arm(R.T @ ((P0 + P1) / 2.0 - pos))


def cam_to_seam():
    """카메라에서 지금 용접선 좌표(선분)까지 거리 (m)"""
    pos, R, _ = body()
    c = pos + R @ fk(cam_chain, arm_now())[0]
    t = float(np.clip((c - P0) @ (P1 - P0) / ((P1 - P0) @ (P1 - P0)), 0.0, 1.0))
    return float(np.linalg.norm(c - (P0 + t * (P1 - P0))))


track_log = []   # --track: 다시 찾은 기록


def track_update():
    """--track: 용접선을 다시 찾아 P0, P1과 걸어갈 자리를 고친다. 못 찾거나 너무 가까우면 마지막 좌표를 그대로 둔다"""
    global P0, P1
    k = len(track_log) + 1
    dist = cam_to_seam()
    rec = {"k": k, "t_s": round(state["t"] - t0, 2), "cam_dist_m": round(dist, 3), "updated": False}
    track_log.append(rec)
    if dist < TRACK_MIN_DIST:
        rec["reason"] = f"{TRACK_MIN_DIST}m 안쪽"
    else:
        for _ in range(int(TRACK_SETTLE / DT)):   # 멈춰서 찍음 (걷는 중에는 몸이 흔들려서 좌표가 어긋남)
            state["arm"] = state["arm"] + np.clip(look_now() - state["arm"], -ARM_STEP, ARM_STEP)
            tick()
        m, info = measure_seam(f"2_track_{k}")
        if m is None:
            rec["reason"] = f"못 찾음 (빨간 픽셀 {info['pixels']}개, depth 유효 {info['valid']}개)"
        elif m["cam_dist"] < TRACK_MIN_DIST:
            rec["reason"] = f"{TRACK_MIN_DIST}m 안쪽"
            rec["cam_dist_m"] = round(m["cam_dist"], 3)
        else:
            N0, N1 = (m["p0"], m["p1"]) if m["p0"][1] <= m["p1"][1] else (m["p1"], m["p0"])
            if np.linalg.norm(N1 - N0) < 0.9 * np.linalg.norm(P1 - P0):   # 일부만 보였으면 직선만 고치고 양 끝은 전 좌표를 그 직선에 내림
                dvec = (N1 - N0) / np.linalg.norm(N1 - N0)
                N0, N1 = N0 + ((P0 - N0) @ dvec) * dvec, N0 + ((P1 - N0) @ dvec) * dvec
            rec.update({"updated": True, "cam_dist_m": round(m["cam_dist"], 3), "shift_mm": [float(np.linalg.norm(N0 - P0) * 1000), float(np.linalg.norm(N1 - P1) * 1000)],
                        "end_err_mm": [float(np.linalg.norm(N0 - TRUE_A) * 1000), float(np.linalg.norm(N1 - TRUE_B) * 1000)]})
            P0, P1 = N0, N1
            set_goal()
    print(f"AUTO track {k}: t {rec['t_s']:.1f}s, 카메라~선 {rec['cam_dist_m']:.2f}m, " +
          (f"갱신 (전 좌표에서 {rec['shift_mm'][0]:.1f} / {rec['shift_mm'][1]:.1f}mm, 양 끝점 오차 {rec['end_err_mm'][0]:.1f} / {rec['end_err_mm'][1]:.1f}mm)" if rec["updated"]
           else f"마지막 좌표 사용: {rec['reason']}"), flush=True)


ARM_STEP = math.radians(ARM_SPEED_DEG) * DT
move_arm(look_now() if args.track else np.radians(WALK_POSE_DEG), hold=0.5)
set_goal()


def fallen(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2])))) > 25.0


# 목표 자리에서 왔다 갔다 하지 않게 세 번에 나눠 간다: (A) 목표보다 PRE_DIST 뒤까지 → (B) 제자리에서 방향 맞춤 → (C) 천천히 직진해서 목표에서 멈춤
arrived, phase_name, tries, creep_bias = False, "A", 0, 0.0
steps, last_half = 0, int(state["phase"] * 2)
while state["t"] - t0 < WALK_TIMEOUT:
    pos, R, yaw = body()
    if fallen(R):
        break
    if args.track:
        if int(state["phase"] * 2) != last_half:   # 걸음 주기의 절반마다 한 걸음
            last_half, steps = int(state["phase"] * 2), steps + 1
        if steps >= TRACK_EVERY_STEPS:
            steps = 0
            track_update()
            continue
        state["arm"] = state["arm"] + np.clip(look_now() - state["arm"], -ARM_STEP, ARM_STEP)
    if phase_name == "A":
        d = pre_xy - pos[:2]
        dist = float(np.linalg.norm(d))
        if dist < PRE_TOL or float(d @ head_dir) < 0.0:   # 도착했거나 이미 지나침
            phase_name = "B"
            continue
        herr = wrap(math.atan2(d[1], d[0]) - yaw)
        if abs(herr) > 0.5:   # 방향이 많이 틀어졌으면 제자리 회전
            vx, wz = 0.0, float(np.clip(KW * herr, -1.0, 1.0))
        else:
            vx, wz = float(np.clip(KV * dist, 0.3, 1.0)), float(np.clip(KW * herr, -1.0, 1.0))
    elif phase_name == "B":
        yerr = wrap(goal_yaw - yaw)
        if abs(yerr) < YAW_TOL:
            phase_name = "C"
            continue
        vx, wz = 0.0, float(np.sign(yerr) * max(0.2, min(1.0, KW * abs(yerr))))
    else:
        d = goal_xy - pos[:2]
        fwd = float(d @ head_dir)                                  # 앞으로 남은 거리
        lat = float(d @ np.array([-head_dir[1], head_dir[0]]))     # 왼쪽으로 벗어난 거리
        if fwd < POS_TOL - creep_bias:
            # 멈추면 다리가 제자리로 돌아오면서 몸이 조금 뒤로 밀린다. 1초 서서 다시 재고, 모자라면 그만큼 더 가서 멈춘다
            for _ in range(60):
                tick()
            pos, R, yaw = body()
            left = float((goal_xy - pos[:2]) @ head_dir)
            tries += 1
            if left < POS_TOL + 0.001 or tries >= 5:
                arrived = True
                break
            creep_bias = min(0.02, creep_bias + 0.5 * left)
            continue
        yerr = wrap(goal_yaw + float(np.clip(3.0 * lat, -0.25, 0.25)) - yaw)   # 옆으로 벗어난 만큼 조금 틀어서 감
        vx, wz = float(np.clip(KV * fwd, 0.15, 0.5)), float(np.clip(KW * yerr, -0.5, 0.5))
    tick(vx, wz)
for _ in range(90):   # 멈춰서 1.5초
    tick()
pos, _, yaw = body()
# 실제 용접선으로 정한 목표 자리와 실제 몸 위치 비교 (set_goal과 같은 식)
pt, _, yt = body_true()
mid_t = (TRUE_A + TRUE_B) / 2.0
u_t = (TRUE_B - TRUE_A)[:2] / np.linalg.norm((TRUE_B - TRUE_A)[:2])
n_t = np.array([-u_t[1], u_t[0]])
if (pt[:2] - mid_t[:2]) @ n_t < 0:
    n_t = -n_t
goal_t = mid_t[:2] + n_t * (STANDOFF + SHOULDER_X)
d_t = goal_t - pt[:2]
oe = odom_err()
walk_text = f"목표 {np.round(goal_xy, 3).tolist()}, 도착 {np.round(pos[:2], 3).tolist()} (오차 {np.linalg.norm(goal_xy - pos[:2]) * 100:.1f}cm, 방향 오차 {math.degrees(wrap(goal_yaw - yaw)):.1f}°)"
result["walk"] = {"goal_xy": goal_xy.tolist(), "final_xy": pos[:2].tolist(), "yaw_err_deg": math.degrees(wrap(goal_yaw - yaw)),
                  "fwd_err_cm": float((goal_xy - pos[:2]) @ head_dir) * 100.0, "lat_err_cm": float((goal_xy - pos[:2]) @ np.array([-head_dir[1], head_dir[0]])) * 100.0,
                  "stop_checks": tries, "phase": phase_name, "time_s": round(state["t"] - t0, 2),   # stop_checks: 멈춰서 다시 잰 횟수 (2 이상이면 모자라서 더 간 것)
                  # 실제 값: 실제 용접선 기준 목표 자리와 실제 몸 위치 (--odom-noise가 없으면 위 값과 거의 같음)
                  "true_goal_xy": goal_t.tolist(), "true_final_xy": pt[:2].tolist(), "true_err_cm": float(np.linalg.norm(d_t) * 100.0),
                  "true_fwd_err_cm": float(d_t @ -n_t) * 100.0, "true_lat_err_cm": float(d_t @ np.array([n_t[1], -n_t[0]])) * 100.0,
                  "true_yaw_err_deg": math.degrees(wrap(math.atan2(n_t[1], n_t[0]) + math.pi - yt))}
walk_text += f", 실제 선 기준 도착 오차 {np.linalg.norm(d_t) * 100:.1f}cm"
if args.odom_noise:
    result["odom"] = {"level": args.odom_noise, "sigma_xy_m": ODOM_NOISE[args.odom_noise][0], "sigma_yaw_deg": ODOM_NOISE[args.odom_noise][1],
                      "steps": odom_info["steps"], "arrive_pos_err_mm": oe[0], "arrive_yaw_err_deg": oe[1]}
    walk_text += f", 오도메트리 {odom_info['steps']}걸음 드리프트 {oe[0]:.0f}mm / {oe[1]:+.1f}°"
if args.track:
    result["track"] = track_log
    n_upd = sum(r["updated"] for r in track_log)
    walk_text += f", 걷는 중 다시 찾기 {len(track_log)}번 (갱신 {n_upd}, 마지막 좌표 사용 {len(track_log) - n_upd})"
    result["track_end_err_mm"] = [float(np.linalg.norm(P0 - TRUE_A) * 1000), float(np.linalg.norm(P1 - TRUE_B) * 1000)]   # 걷기가 끝났을 때 쓰는 좌표의 양 끝점 오차
if not arrived:
    rows.append(("2 접근", False, "걷기 실패 (시간 초과 또는 넘어짐). " + walk_text, state["t"] - t0))
    finish()


def to_body(p):
    pos, R, _ = body()
    return R.T @ (p - pos)


def reach_range(a, b):
    """a→b를 1cm마다 IK로 풀어서, 중점에서 이어서 닿는 구간 [s0, s1] (m)과 그 구간 시작 자세를 구한다"""
    L = float(np.linalg.norm(b - a))
    ss = np.linspace(0.0, L, int(round(L / 0.01)) + 1)   # 약 1cm 간격, 양 끝 포함
    k_mid = len(ss) // 2
    q_mid, _ = ik_fresh(to_body(a + (b - a) * (ss[k_mid] / L)))
    if q_mid is None:
        return None
    lo = hi = k_mid
    q, q_lo = q_mid, q_mid
    for k in range(k_mid - 1, -1, -1):
        q, err = ik(to_body(a + (b - a) * (ss[k] / L)), q)
        if err > IK_TOL:
            break
        lo, q_lo = k, q
    q = q_mid
    for k in range(k_mid + 1, len(ss)):
        q, err = ik(to_body(a + (b - a) * (ss[k] / L)), q)
        if err > IK_TOL:
            break
        hi = k
    return ss[lo], ss[hi], q_lo, L


# 탐색은 멀리서(0.8m쯤) 본 거라 용접선이 1~2픽셀이고 끝이 흐려서 양 끝점이 몇 mm~1cm 어긋난다.
# 도착한 자리에서 카메라로 양 끝을 하나씩 가까이서 보고 끝점을 다시 잡는다 (직선 위치는 3번 재측정에서 고침)
stage_now[0] = "2 접근(끝점 확인)"
end_log = []
for i in (0, 1):
    P_est = P1 if i else P0
    pos, R, _ = body()
    move_arm(look_arm(R.T @ (P_est - pos)), hold=0.5)
    m, info = measure_seam(f"2_end{i}")
    rec = {"end": i, "updated": False}
    if m is None:
        rec["reason"] = f"못 찾음 (빨간 픽셀 {info['pixels']}개, depth 유효 {info['valid']}개, 15cm 미만 {info.get('too_close', 0)}개)"
    else:
        p_new, inside = min(((m["p0"], m["in0"]), (m["p1"], m["in1"])), key=lambda c: float(np.linalg.norm(c[0] - P_est)))
        rec["cam_dist_m"] = round(m["cam_dist"], 3)
        if not inside:
            rec["reason"] = "끝이 화면 밖"
        elif np.linalg.norm(p_new - P_est) > 0.15:
            rec["reason"] = f"탐색 좌표와 {np.linalg.norm(p_new - P_est) * 100:.0f}cm 차이라 안 씀"
        else:
            rec.update({"updated": True, "shift_mm": float(np.linalg.norm(p_new - P_est) * 1000),
                        "err_mm": float(min(np.linalg.norm(p_new - TRUE_A), np.linalg.norm(p_new - TRUE_B)) * 1000)})
            if i:
                P1 = p_new
            else:
                P0 = p_new
    end_log.append(rec)
    print(f"AUTO 끝점 {'끝' if i else '시작'}: " + (f"카메라~선 {rec['cam_dist_m']:.2f}m, {rec['shift_mm']:.1f}mm 고침 (끝점 오차 {rec['err_mm']:.1f}mm)" if rec["updated"] else f"탐색 좌표 그대로: {rec['reason']}"), flush=True)
result["end_refine"] = end_log
walk_text += ", 끝점 다시 봄: " + " / ".join(f"{r['shift_mm']:.1f}mm 고침" if r["updated"] else f"그대로({r['reason']})" for r in end_log)

stage_now[0] = "2 접근(팔)"
rr = reach_range(P0, P1)
if rr is None:
    rows.append(("2 접근", False, "도착했지만 용접선 중점에 팔이 안 닿음. " + walk_text, state["t"] - t0))
    finish()
s0, s1, q_start, L = rr
hover_dir = (np.array([n[0], n[1], 0.0]) + np.array([0.0, 0.0, 1.0])) / math.sqrt(2.0)   # 모서리에서 로봇 쪽 위로
start_pt = P0 + (P1 - P0) * (s0 / L)
q_hover, err = ik(to_body(start_pt + HOVER * hover_dir), q_start)
if err > IK_TOL:
    q_hover = q_start
move_arm(q_hover)
rows.append(("2 접근", True, walk_text + f", 한 자리에서 닿는 구간 {s0 * 100:.0f}~{s1 * 100:.0f}cm / {L * 100:.0f}cm", state["t"] - t0))
print("AUTO 2 접근 끝:", rows[-1][2], flush=True)

# ---------------- 3. 재측정 ----------------
stage_now[0] = "3 재측정"
t0 = state["t"]
m3, info = measure_seam("3_remeasure")
if m3 is None:
    text = f"depth가 안 나와서 1번 좌표를 그대로 씀 (빨간 픽셀 {info['pixels']}개, depth 유효 {info['valid']}개, 15cm 미만 {info.get('too_close', 0)}개)"
    result["remeasure"] = {"used": False, **{k: v for k, v in info.items() if k in ("pixels", "valid", "too_close")}}
else:
    # 가까이서 본 직선으로 위치와 방향을 고치고, 양 끝은 1번에서 구한 점을 그 직선에 내린 자리로 둔다 (가까이서는 양 끝이 화면 밖일 수 있음)
    c, dvec = m3["p0"], (m3["p1"] - m3["p0"]) / np.linalg.norm(m3["p1"] - m3["p0"])
    Q0, Q1 = c + ((P0 - c) @ dvec) * dvec, c + ((P1 - c) @ dvec) * dvec
    text = f"픽셀 {m3['used']}개, 카메라~선 {m3['cam_dist'] * 100:.0f}cm, 1번 좌표에서 {np.linalg.norm(Q0 - P0) * 1000:.1f} / {np.linalg.norm(Q1 - P1) * 1000:.1f}mm 고침"
    result["remeasure"] = {"used": True, "shift_mm": [float(np.linalg.norm(Q0 - P0) * 1000), float(np.linalg.norm(Q1 - P1) * 1000)]}
    P0, P1 = Q0, Q1
rows.append(("3 재측정", True, text, state["t"] - t0))
print("AUTO 3 재측정 끝:", rows[-1][2], flush=True)

# ---------------- 4. 용접 ----------------
stage_now[0] = "4 용접"
t0 = state["t"]
log = []
corr = np.zeros(3)   # 관절이 목표에 조금 못 미치는 만큼(처짐) 목표를 밀어 주는 값
fail_note = []


def track(target, record):
    """팁을 target(월드)으로. 실제 관절로 구한 팁 위치와의 차이를 조금씩 쌓아서 보정한다. 반환: IK가 풀렸는지"""
    global corr
    pos, R, _ = body()
    tip_meas = pos + R @ tip_fk(arm_now())
    new_corr = np.clip(corr + 0.05 * (target - tip_meas), -0.01, 0.01)
    # 닿는 거리 끝에서는 보정을 더한 목표가 팔 범위를 벗어날 수 있다. 그때는 보정을 줄여서 다시 푼다
    for c in (new_corr, corr, 0.5 * corr, np.zeros(3)):
        q, err = ik(R.T @ (target + c - pos), state["arm"])
        if err <= IK_TOL:
            corr = c
            break
    else:
        fail_note.append(f"IK 안 풀림: 남은 오차 {err * 1000:.1f}mm, 목표(월드) {np.round(target, 3).tolist()}")
        return False
    state["arm"] = q
    tick()
    if record:
        tip = tip_true()
        e, s_cm = seam_err_mm(tip)
        tilt = 180.0 - abs(math.degrees(float(np.sum(arm_now()[1:]))))
        log.append((round(state["t"] - t0, 3), round(s_cm, 2), round(e, 2), round(float(np.linalg.norm(tip - target) * 1000), 2), round(tilt, 1)))
    return True


start_pt, end_pt = P0 + (P1 - P0) * (s0 / L), P0 + (P1 - P0) * (s1 / L)
ok = True
for i in range(60):   # 띄운 자리에서 시작점으로 1초
    ok = ok and track(start_pt + HOVER * hover_dir * (1.0 - (i + 1) / 60.0), False)
for _ in range(30):   # 시작점에서 0.5초 (보정이 자리 잡게)
    ok = ok and track(start_pt, False)
save_frame("4_weld_start")
n_steps = max(1, int(round((s1 - s0) / WELD_SPEED / DT)))
done_s = s0
for i in range(n_steps + 1):
    if not ok:
        break
    s = s0 + (s1 - s0) * i / n_steps
    ok = track(P0 + (P1 - P0) * (s / L), True)
    if ok:
        done_s = s
    if args.save and i == n_steps // 2:
        save_frame("4_weld_mid")
save_frame("4_weld_end")
errs = np.array([r[2] for r in log]) if log else np.array([np.nan])
covered = [r[1] for r in log]
full = ok and s0 < 0.005 and s1 > L - 0.005   # 탐색에서 찾은 구간을 끝까지 갔는지 (참고용. 성공 기준은 아래 실제 선 기준)
TRUE_L = float(np.linalg.norm(TRUE_B - TRUE_A))
cover = (min(max(covered), TRUE_L * 100.0) - max(min(covered), 0.0)) / 100.0 if log else 0.0   # 실제 용접선 위에서 용접한 길이 (m). 선 밖으로 나간 부분은 안 셈
cover_ok = cover >= SUCCESS_COVER * TRUE_L - 1e-9
os.makedirs(args.out, exist_ok=True)
with open(os.path.join(args.out, f"{TAG}_weld.csv"), "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["t_s", "along_true_seam_cm", "tip_to_true_seam_mm", "tip_to_target_mm", "tilt_from_down_deg"])
    w.writerows(log)
text = (f"용접한 구간 {s0 * 100:.0f}~{done_s * 100:.0f}cm / {L * 100:.0f}cm (실제 선 기준 {min(covered):.1f}~{max(covered):.1f}cm), " if log else "한 스텝도 못 감, ") \
    + f"팁~실제 용접선 평균 {np.nanmean(errs):.1f} / 최대 {np.nanmax(errs):.1f}mm, 스텝 {len(log)}개" \
    + (f", 기울기 {min(r[4] for r in log):.0f}~{max(r[4] for r in log):.0f}°" if log else "") \
    + f", 실제 선 {TRUE_L * 100:.0f}cm 중 {cover * 100:.1f}cm ({cover / TRUE_L * 100:.1f}%)" \
    + (f" [{fail_note[0]}]" if fail_note else "") + ("" if full else " → 찾은 구간을 끝까지 못 감") + ("" if cover_ok else f" → 실제 선의 {SUCCESS_COVER * 100:.0f}% 미만") + ("" if np.nanmax(errs) <= SUCCESS_MAX_MM else f" → 최대 오차 {SUCCESS_MAX_MM:.0f}mm 초과")
rows.append(("4 용접", bool(cover_ok and np.nanmax(errs) <= SUCCESS_MAX_MM), text, state["t"] - t0))
result["weld"] = {"reach_cm": [s0 * 100, s1 * 100], "done_cm": done_s * 100, "length_cm": L * 100, "err_mean_mm": float(np.nanmean(errs)),
                  "err_max_mm": float(np.nanmax(errs)), "steps": len(log), "full": bool(full),
                  "true_cover_cm": cover * 100, "true_cover_ratio": cover / TRUE_L, "true_range_cm": [min(covered), max(covered)] if log else None, "cover_ok": bool(cover_ok)}
finish()
