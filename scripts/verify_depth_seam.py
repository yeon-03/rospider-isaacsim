"""손목 뎁스 카메라로 용접선 3D 위치를 구해서 실제 좌표와 비교 (Isaac Sim 5.1, headless)

탐색 자세에서 한 프레임을 찍고
  (1) rgb에서 빨간 용접선 픽셀을 색으로 찾고
  (2) 그 픽셀의 depth로 카메라 기준 3D 점을 구하고
  (3) 팔 관절 각도(URDF FK)로 몸 기준, 몸 위치로 월드 좌표로 바꿔서
weld_scene.py의 SEAM_START/END와 비교한다 (mm).

실행:
    source env_isaacsim51/bin/activate
    OMNI_KIT_ACCEPT_EULA=YES python scripts/verify_depth_seam.py
    OMNI_KIT_ACCEPT_EULA=YES python scripts/verify_depth_seam.py --noise              # depth에 가우시안 노이즈
    OMNI_KIT_ACCEPT_EULA=YES python scripts/verify_depth_seam.py --heights 0.15 --dists 0.8 --save

탐색 거리 = 몸(base_footprint)에서 용접선까지 수평 거리. 로봇은 용접선을 정면으로 본다.
탐색 자세는 out/poses.json의 '탐색'을 쓰고, 없으면 SEARCH_POSE_DEG.
몸 위치는 시뮬 값을 그대로 쓴다 (실물에서는 오도메트리 오차가 더해진다).
"""
import argparse
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import weld_scene  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("usd", nargs="?", default=os.path.join(ROOT, "usd51", "rospider.usd"))
parser.add_argument("--urdf", default=os.path.join(ROOT, "rospider.urdf"))
parser.add_argument("--poses", default=os.path.join(ROOT, "out", "poses.json"))
parser.add_argument("--heights", type=float, nargs="+", default=[0.05, 0.15, 0.25], help="용접선 높이(m)")
parser.add_argument("--dists", type=float, nargs="+", default=[0.5, 0.8, 1.2], help="탐색 거리(m)")
parser.add_argument("--noise", action="store_true", help="depth에 가우시안 노이즈를 넣은 결과도 같이 냄")
parser.add_argument("--noise-mm", type=float, default=8.0, help="1m에서 노이즈 표준편차(mm). 거리의 제곱에 비례해서 커지는 것으로 가정")
parser.add_argument("--noise-trials", type=int, default=20)
parser.add_argument("--seed", type=int, default=0)
parser.add_argument("--save", action="store_true", help="rgb와 찾은 픽셀 표시를 out/verify_depth_seam/에 저장")
args = parser.parse_args()
USD = os.path.abspath(args.usd)
OUT = os.path.join(ROOT, "out", "verify_depth_seam")

# Aurora930 Pro 사양표 기준 (capture_rgbd.py와 같은 값)
CAM_W, CAM_H = 640, 400
CAM_HFOV_DEG = 74.0
CAM_H_APERTURE = 20.955
DEPTH_MIN, DEPTH_MAX = 0.15, 3.00   # m
CAM_NAME = "depth_camera"
RED_DIFF = 60   # 빨간 픽셀 기준: R이 G, B보다 이만큼 큼. 1m 넘는 거리에서는 선이 1픽셀이라 색이 옅어져서 비율 대신 차이로 봄
FX = (CAM_W / 2.0) / math.tan(math.radians(CAM_HFOV_DEG / 2.0))   # 픽셀 단위 초점거리 (정사각 픽셀)
CX, CY = CAM_W / 2.0, CAM_H / 2.0

# 걷기 스크립트(rospider_wasd.py)와 같은 서보 게인. USD 드라이브 단위는 degree 기준
KP, KD, MAX_TORQUE, MAX_VEL_DEG = 1.0, 0.02, 2.0, 400.0
SPAWN_Z = 0.17
ARM = ["joint1", "joint2", "joint3", "joint4", "joint5"]
SEARCH_POSE_DEG = {"joint1": 0.0, "joint2": 0.0, "joint3": -100.0, "joint4": 0.0}   # poses.json에 '탐색'이 없을 때

pose_src = "SEARCH_POSE_DEG"
if os.path.isfile(args.poses):
    for p in json.load(open(args.poses, encoding="utf-8")).get("poses", []):
        if p.get("name") == "탐색":
            tgt = p.get("joint_target_deg") or p
            SEARCH_POSE_DEG = {n: float(tgt[n]) for n in ARM[:4]}
            pose_src = os.path.relpath(args.poses, ROOT)
SEARCH_POSE_DEG["joint5"] = 0.0


# ---------------- URDF FK (check_ik_reach.py와 같은 방식) ----------------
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
        chain.append((j.get("name"), j.get("type"), np.array(xyz), rpy_mat(*rpy), [float(v) for v in ax.get("xyz").split()] if ax is not None else None))
        link = j.find("parent").get("link")
    return link, chain[::-1]


def fk(chain, q):
    """q: {조인트 이름: rad} -> (위치, 회전), 루트 링크 기준"""
    R, p = np.eye(3), np.zeros(3)
    for name, typ, xyz, Rrpy, axis in chain:
        p = p + R @ xyz
        R = R @ Rrpy
        if typ != "fixed":
            R = R @ axis_mat(axis, q.get(name, 0.0))
    return p, R


def quat_mat(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


root_link, cam_chain = load_chain(args.urdf, "depth_cam_frame")   # 광학 프레임: +Z 전방, +X 오른쪽, +Y 아래

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import omni.usd
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.sensors.camera import Camera
from PIL import Image
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics


def capture(seam_z, dist):
    """장면을 만들고 탐색 자세에서 한 프레임. 반환: rgb, depth(m), 관절 dict(rad), 몸 위치, 몸 쿼터니언(wxyz), 시뮬의 카메라 위치"""
    weld_scene.set_seam_z(seam_z)
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=1.0 / 60.0)
    stage = omni.usd.get_context().get_stage()
    world.scene.add_default_ground_plane(static_friction=1.0, dynamic_friction=1.0, restitution=0.0)
    UsdLux.DomeLight.Define(stage, "/World/Dome").CreateIntensityAttr(1000.0)
    weld_scene.build_weld_scene(stage)
    add_reference_to_stage(USD, "/World/rospider")
    art_root = frame = None
    for p in Usd.PrimRange(stage.GetPrimAtPath("/World/rospider")):
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            art_root = p.GetPath().pathString
        if p.GetName() == "depth_cam_frame" and frame is None:
            frame = p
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
    cam_path = frame.GetPath().AppendChild(CAM_NAME).pathString
    cam_prim = UsdGeom.Camera.Define(stage, cam_path)
    UsdGeom.Xformable(cam_prim).AddRotateXOp().Set(180.0)   # 광학 프레임(+Z 전방) -> USD 카메라(-Z 전방)
    cam_prim.CreateHorizontalApertureAttr(CAM_H_APERTURE)
    cam_prim.CreateVerticalApertureAttr(CAM_H_APERTURE * CAM_H / CAM_W)
    cam_prim.CreateFocalLengthAttr((CAM_H_APERTURE / 2.0) / math.tan(math.radians(CAM_HFOV_DEG / 2.0)))
    cam_prim.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))

    robot = world.scene.add(SingleArticulation(prim_path=art_root, name="rospider"))
    cam = Camera(prim_path=cam_path, resolution=(CAM_W, CAM_H))
    world.reset()
    robot.set_world_pose(position=np.array([weld_scene.SEAM_START[0] - dist, 0.0, SPAWN_Z]))
    cam.initialize()
    cam.add_distance_to_image_plane_to_frame()
    dof = list(robot.dof_names)
    idx = np.array([dof.index(n) for n in ARM])
    goal = np.radians([SEARCH_POSE_DEG[n] for n in ARM])
    ctrl = robot.get_articulation_controller()
    for i in range(360 + 240):   # 3초 램프 + 2초 유지
        a = min(1.0, (i + 1) / 360)
        ctrl.apply_action(ArticulationAction(joint_positions=a * goal, joint_indices=idx))
        world.step(render=True)
    rgb = cam.get_rgba()[:, :, :3].copy()
    depth = np.array(cam.get_depth(), dtype=np.float64)
    q = dict(zip(ARM, [float(v) for v in robot.get_joint_positions()[idx]]))
    pos, quat = robot.get_world_pose()
    cam_true = np.array(UsdGeom.Xformable(frame).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())
    world.clear_instance()
    omni.usd.get_context().new_stage()
    return rgb, depth, q, np.array(pos, dtype=float), [float(v) for v in quat], cam_true


def red_mask(rgb):
    r, g, b = (rgb[:, :, i].astype(int) for i in range(3))
    return (r - g > RED_DIFF) & (r - b > RED_DIFF)


def to_world(us, vs, z, q, pos, quat):
    """픽셀 + depth -> 카메라 -> 몸 -> 월드"""
    pc = np.stack([(us + 0.5 - CX) * z / FX, (vs + 0.5 - CY) * z / FX, z], axis=1)
    p_cam, R_cam = fk(cam_chain, q)
    pb = p_cam[None, :] + pc @ R_cam.T
    return pos[None, :] + pb @ quat_mat(*quat).T


def errors(pw, a, b):
    """월드 점들을 실제 용접선과 비교. 반환: 선까지 거리 평균/최대(mm), 찾은 양끝과 실제 양끝의 차이(mm), 찾은 길이(m)"""
    u = (b - a) / np.linalg.norm(b - a)
    t = (pw - a[None, :]) @ u
    perp = np.linalg.norm(pw - (a[None, :] + t[:, None] * u[None, :]), axis=1)
    # 찾은 점들에 직선을 맞추고(PCA), 그 직선 위의 양끝을 구한다
    c = pw.mean(axis=0)
    d = np.linalg.svd(pw - c[None, :])[2][0]
    if d @ u < 0:
        d = -d
    s = (pw - c[None, :]) @ d
    e0, e1 = c + s.min() * d, c + s.max() * d
    ang = math.degrees(math.acos(min(1.0, abs(float(d @ u)))))
    return perp.mean() * 1000, perp.max() * 1000, np.linalg.norm(e0 - a) * 1000, np.linalg.norm(e1 - b) * 1000, s.max() - s.min(), ang


rng = np.random.default_rng(args.seed)
print(f"VER 탐색 자세(도): {SEARCH_POSE_DEG} ({pose_src})", flush=True)
print(f"VER 카메라: {CAM_W}x{CAM_H}, HFOV {CAM_HFOV_DEG}°, depth 유효 {DEPTH_MIN}~{DEPTH_MAX}m. 빨간 픽셀 기준: R-G>{RED_DIFF}, R-B>{RED_DIFF}", flush=True)
if args.noise:
    print(f"VER 노이즈: 표준편차 {args.noise_mm}mm x (거리/1m)^2 가우시안, {args.noise_trials}번 평균 (가정한 모델)", flush=True)
print(f"VER {'높이(cm)':>7} {'거리(m)':>6} | {'양끝 화각':>7} | {'빨간 픽셀':>7} | {'카메라~선(m)':>10} | {'FK 카메라 오차(mm)':>15} | "
      f"{'선까지 평균/최대(mm)':>17} | {'시작점/끝점 오차(mm)':>18} | {'찾은 길이(cm)':>11} | {'방향 오차(°)':>9}" + (" | 노이즈: 선까지 평균/최대, 시작/끝 오차(mm), 방향(°)" if args.noise else ""), flush=True)
for z_seam in args.heights:
    for dist in args.dists:
        rgb, depth, q, pos, quat, cam_true = capture(z_seam, dist)
        a, b = np.array(weld_scene.SEAM_START, dtype=float), np.array(weld_scene.SEAM_END, dtype=float)
        p_cam, R_cam = fk(cam_chain, q)
        Rb = quat_mat(*quat)
        cam_w = pos + Rb @ p_cam
        fk_err = np.linalg.norm(cam_w - cam_true) * 1000

        def proj(pt):   # 실제 끝점이 화각 안인지 (가려짐은 안 봄)
            c = R_cam.T @ (Rb.T @ (pt - pos) - p_cam)
            return c[2] > 0 and 0 <= CX + FX * c[0] / c[2] < CAM_W and 0 <= CY + FX * c[1] / c[2] < CAM_H

        ends = ("안" if proj(a) else "밖") + "/" + ("안" if proj(b) else "밖")
        mask = red_mask(rgb)
        vs, us = np.nonzero(mask)
        zz = depth[vs, us]
        ok = np.isfinite(zz) & (zz >= DEPTH_MIN) & (zz <= DEPTH_MAX)
        us, vs, zz = us[ok], vs[ok], zz[ok]
        head = f"VER {z_seam * 100:>9.0f} {dist:>7.1f} | {ends:>9} | {len(us):>9} | "
        if args.save:
            os.makedirs(OUT, exist_ok=True)
            vis = rgb.copy()
            vis[mask] = (0, 255, 0)
            tag = f"z{z_seam * 100:.0f}_d{dist * 100:.0f}"
            Image.fromarray(rgb).save(os.path.join(OUT, f"{tag}_rgb.png"))
            Image.fromarray(vis).save(os.path.join(OUT, f"{tag}_mask.png"))
        if len(us) < 5:
            print(head + "용접선 픽셀을 못 찾음 (화각 밖이거나 가려짐)", flush=True)
            continue
        pw = to_world(us, vs, zz, q, pos, quat)
        m, mx, e0, e1, length, ang = errors(pw, a, b)
        line = head + f"{zz.mean():>12.3f} | {fk_err:>18.1f} | {m:>10.1f} / {mx:<8.1f} | {e0:>9.1f} / {e1:<9.1f} | {length * 100:>13.1f} | {ang:>11.2f}"
        if args.noise:
            res = []
            for _ in range(args.noise_trials):
                zn = zz + rng.normal(0.0, args.noise_mm / 1000.0 * zz ** 2)
                res.append(errors(to_world(us, vs, zn, q, pos, quat), a, b))
            r = np.mean(res, axis=0)
            line += f" | {r[0]:.1f} / {r[1]:.1f}, {r[2]:.1f} / {r[3]:.1f}, {r[5]:.2f}"
        print(line, flush=True)
app.close()
