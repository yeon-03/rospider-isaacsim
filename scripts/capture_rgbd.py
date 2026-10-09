"""손목 뎁스 카메라 RGB + depth 한 프레임 저장 (Isaac Sim 5.1, headless)

depth_cam_frame 아래에 Camera prim이 있으면 그걸 쓰고, 없으면 실행 중인 stage에만 만든다 (USD 파일은 안 바뀜).
저장: rgb.png, depth_mm.png (16bit, mm, 값 없음=0), depth_vis.png (8bit, 0.15~3m, 가까울수록 밝음)

실행:
    source env_isaacsim51/bin/activate
    OMNI_KIT_ACCEPT_EULA=YES python scripts/capture_rgbd.py [USD 경로] [--out 폴더]
    OMNI_KIT_ACCEPT_EULA=YES python scripts/capture_rgbd.py --weld --out out/capture_rgbd_weld   # 색 상자 대신 용접 장면
"""
import argparse
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

parser = argparse.ArgumentParser()
parser.add_argument("usd", nargs="?", default=os.path.join(ROOT, "usd51", "rospider.usd"))
parser.add_argument("--out", default=os.path.join(ROOT, "out", "capture_rgbd"))
parser.add_argument("--arm-deg", type=float, nargs=5, metavar=("J1", "J2", "J3", "J4", "J5"), help="팔 자세(도). 없으면 ARM_POSE_DEG")
parser.add_argument("--weld", action="store_true", help="색 상자 대신 weld_scene.py의 ㄴ자 판, seam_line, 용접봉을 넣음")
args = parser.parse_args()
USD = os.path.abspath(args.usd)
OUT = os.path.abspath(args.out)

# Aurora930 Pro 사양표 기준 (Hiwonder 제품 페이지 Aurora930 Pro Specifications,
# 같은 값: Deptrum Aurora 930 https://www.deptrum.com/en/site/product_details/318)
#   해상도 640x400, 화각 74° x 51°, 측정 거리 15~300cm, 12fps
# 주의: Hiwonder 위키 사양표는 H71° x V46°, 30~300cm, 5~15fps로 다르게 적혀 있음.
CAM_W, CAM_H = 640, 400
CAM_HFOV_DEG = 74.0                 # horizontalAperture 20.955 기준 focalLength 약 13.90, VFOV 약 50.4°
DEPTH_MIN, DEPTH_MAX = 0.15, 3.00   # m. depth_vis.png 표시 범위 (depth_mm.png는 원본 그대로)
CAM_FPS = 12                        # 데이터 수집 때 쓸 프레임 레이트 (이 스크립트는 한 프레임만 저장)
CAM_NAME = "depth_camera"

# 걷기 스크립트(rospider_wasd.py)와 같은 서보 게인. USD 드라이브 단위는 degree 기준
KP, KD, MAX_TORQUE, MAX_VEL_DEG = 1.0, 0.02, 2.0, 400.0
SPAWN_Z = 0.17
# 팔 자세 (도). joint2~4는 축이 -y라서 음수가 앞으로 숙이는 방향. 0이면 팔이 수직으로 선다.
ARM_POSE_DEG = {"joint1": 0.0, "joint2": -45.0, "joint3": -45.0, "joint4": -30.0, "joint5": 0.0}
if args.arm_deg:
    ARM_POSE_DEG = dict(zip(ARM_POSE_DEG, args.arm_deg))

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import omni.usd
from isaacsim.core.api import World
from isaacsim.core.api.objects import FixedCuboid
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.sensors.camera import Camera
from PIL import Image
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

os.makedirs(OUT, exist_ok=True)
world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=1.0 / 60.0)
stage = omni.usd.get_context().get_stage()
world.scene.add_default_ground_plane(static_friction=1.0, dynamic_friction=1.0, restitution=0.0)
UsdLux.DomeLight.Define(stage, "/World/Dome").CreateIntensityAttr(1000.0)

add_reference_to_stage(USD, "/World/rospider")
robot_prim = stage.GetPrimAtPath("/World/rospider")

# importer 버전마다 prim 경로가 달라서 이름으로 찾는다
art_root = None
frame = None
ee = None
for p in Usd.PrimRange(robot_prim):
    if p.HasAPI(UsdPhysics.ArticulationRootAPI):
        art_root = p.GetPath().pathString
    if p.GetName() == "depth_cam_frame":
        frame = p
    if p.GetName() == "end_effector_link" and ee is None:
        ee = p
    if p.IsA(UsdPhysics.RevoluteJoint):
        # mimic이 남아 있는 USD는 걷기 스크립트처럼 제거 (Ignore Mimic과 같은 효과)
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
if art_root is None or frame is None:
    print("[중단] articulation root 또는 depth_cam_frame을 못 찾음:", USD, flush=True)
    app.close()
    raise SystemExit(1)

if args.weld:
    # 용접 장면 (scripts/weld_scene.py의 상수와 함수를 그대로 씀)
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import weld_scene

    weld_scene.build_weld_scene(stage)
    if ee is not None:
        weld_scene.attach_weld_stick(stage, ee)
else:
    # 카메라에 보일 물체 (로봇 앞 +x)
    colors = {"red": (0.9, 0.1, 0.1), "green": (0.1, 0.8, 0.1), "blue": (0.1, 0.2, 0.9)}
    for i, (name, c) in enumerate(colors.items()):
        world.scene.add(FixedCuboid(
            prim_path=f"/World/Targets/{name}", name=name,
            position=np.array([0.45 + 0.15 * i, -0.15 + 0.15 * i, 0.05]),
            scale=np.array([0.1, 0.1, 0.1]), color=np.array(c),
        ))

existing = [c for c in Usd.PrimRange(frame) if c.IsA(UsdGeom.Camera)]
if existing:
    CAM_PATH = existing[0].GetPath().pathString
    print("CAP 기존 Camera prim 사용:", CAM_PATH, flush=True)
else:
    # depth_cam_frame은 ROS 광학 프레임(+Z 전방, +X 오른쪽, +Y 아래).
    # USD 카메라는 -Z를 보고 +Y가 위라서 X축으로 180도 돌린다.
    CAM_PATH = frame.GetPath().AppendChild(CAM_NAME).pathString
    cam_prim = UsdGeom.Camera.Define(stage, CAM_PATH)
    UsdGeom.Xformable(cam_prim).AddRotateXOp().Set(180.0)
    h_ap = 20.955
    cam_prim.CreateHorizontalApertureAttr(h_ap)
    cam_prim.CreateVerticalApertureAttr(h_ap * CAM_H / CAM_W)
    cam_prim.CreateFocalLengthAttr((h_ap / 2.0) / math.tan(math.radians(CAM_HFOV_DEG / 2.0)))
    cam_prim.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))
    print("CAP Camera prim 없음 → stage에만 생성:", CAM_PATH, flush=True)

robot = world.scene.add(SingleArticulation(prim_path=art_root, name="rospider"))
cam = Camera(prim_path=CAM_PATH, resolution=(CAM_W, CAM_H))

world.reset()
robot.set_world_pose(position=np.array([0.0, 0.0, SPAWN_Z]))
cam.initialize()
cam.add_distance_to_image_plane_to_frame()

dof = list(robot.dof_names)
arm_idx = np.array([dof.index(n) for n in ARM_POSE_DEG])
arm_goal = np.radians(list(ARM_POSE_DEG.values()))
ctrl = robot.get_articulation_controller()
RAMP_STEPS = 360   # 3초에 걸쳐 천천히 이동. 목표를 한 번에 주면 팔 반동으로 로봇이 뒤집힌다.
for i in range(RAMP_STEPS + 240):
    a = min(1.0, (i + 1) / RAMP_STEPS)
    ctrl.apply_action(ArticulationAction(joint_positions=a * arm_goal, joint_indices=arm_idx))
    world.step(render=True)

q = robot.get_joint_positions()
print("CAP base pose:", robot.get_world_pose(), flush=True)
print("CAP arm deg:", {n: round(float(np.degrees(q[dof.index(n)])), 1) for n in ARM_POSE_DEG}, flush=True)

rgb = cam.get_rgba()[:, :, :3]
depth = cam.get_depth()   # distance_to_image_plane, m
Image.fromarray(rgb).save(os.path.join(OUT, "rgb.png"))

fin = np.isfinite(depth)
mm = np.zeros(depth.shape, dtype=np.uint16)
mm[fin] = np.clip(np.round(depth[fin] * 1000.0), 0, 65535).astype(np.uint16)
Image.fromarray(mm).save(os.path.join(OUT, "depth_mm.png"))

valid = fin & (depth >= DEPTH_MIN) & (depth <= DEPTH_MAX)
vis = np.zeros(depth.shape, dtype=np.uint8)
vis[valid] = (255 * (1.0 - (depth[valid] - DEPTH_MIN) / (DEPTH_MAX - DEPTH_MIN))).astype(np.uint8)
Image.fromarray(vis).save(os.path.join(OUT, "depth_vis.png"))

print("CAP rgb:", rgb.shape, rgb.dtype, "mean", round(float(rgb.mean()), 1), flush=True)
print("CAP depth:", depth.shape, depth.dtype, "min", round(float(depth[fin].min()), 3), "max", round(float(depth[fin].max()), 3),
      f"valid({DEPTH_MIN}~{DEPTH_MAX}m) %", round(100.0 * valid.mean(), 1), f"<{DEPTH_MIN}m %", round(100.0 * (fin & (depth < DEPTH_MIN)).mean(), 1), flush=True)
print("CAP saved to", OUT, flush=True)
app.close()
