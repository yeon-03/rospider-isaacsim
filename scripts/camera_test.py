"""뎁스 카메라 테스트 (Isaac Sim 5.1, headless)

depth_cam_frame 아래에 Aurora930 Pro 사양의 카메라를 붙이고 RGB/depth를 out/camera_test/에 저장.

실행:
    source env_isaacsim51/bin/activate
    OMNI_KIT_ACCEPT_EULA=YES python scripts/camera_test.py
"""
import math
import os

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
USD = os.path.join(ROOT, "usd51", "rospider.usd")
OUT = os.path.join(ROOT, "out", "camera_test")

# Aurora930 Pro
CAM_W, CAM_H = 640, 400
CAM_HFOV_DEG = 71.0
DEPTH_MIN, DEPTH_MAX = 0.30, 3.00   # m

# 걷기 스크립트(rospider_wasd.py)와 같은 서보 게인. USD 드라이브 단위는 degree 기준
KP, KD, MAX_TORQUE, MAX_VEL_DEG = 1.0, 0.02, 2.0, 400.0
SPAWN_Z = 0.17
# 팔 자세 (도). joint2~4는 축이 -y라서 음수가 앞으로 숙이는 방향. 0이면 팔이 수직으로 선다.
ARM_POSE_DEG = {"joint1": 0.0, "joint2": -45.0, "joint3": -45.0, "joint4": -30.0, "joint5": 0.0}

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import omni.usd
from isaacsim.core.api import World
from isaacsim.core.api.objects import FixedCuboid
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.sensors.camera import Camera
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

os.makedirs(OUT, exist_ok=True)
world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=1.0 / 60.0)
stage = omni.usd.get_context().get_stage()
world.scene.add_default_ground_plane(static_friction=1.0, dynamic_friction=1.0, restitution=0.0)
UsdLux.DomeLight.Define(stage, "/World/Dome").CreateIntensityAttr(1000.0)

add_reference_to_stage(USD, "/World/rospider")
robot_prim = stage.GetPrimAtPath("/World/rospider")
for p in Usd.PrimRange(robot_prim):
    if p.IsA(UsdPhysics.RevoluteJoint):
        d = UsdPhysics.DriveAPI.Apply(p, "angular")
        d.CreateTypeAttr("force")
        d.CreateStiffnessAttr(KP)
        d.CreateDampingAttr(KD)
        d.CreateMaxForceAttr(MAX_TORQUE)
        d.CreateTargetPositionAttr(0.0)
        p.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(MAX_VEL_DEG)

# 카메라에 보일 물체 (로봇 앞 +x)
colors = {"red": (0.9, 0.1, 0.1), "green": (0.1, 0.8, 0.1), "blue": (0.1, 0.2, 0.9)}
for i, (name, c) in enumerate(colors.items()):
    world.scene.add(FixedCuboid(
        prim_path=f"/World/Targets/{name}", name=name,
        position=np.array([0.45 + 0.15 * i, -0.15 + 0.15 * i, 0.05]),
        scale=np.array([0.1, 0.1, 0.1]), color=np.array(c),
    ))

# 손목 뎁스 카메라: depth_cam_frame은 ROS 광학 프레임(+Z 전방, +X 오른쪽, +Y 아래)이라고 가정.
# USD 카메라는 -Z를 보고 +Y가 위라서 X축으로 180도 돌린다. (가정은 저장된 이미지로 확인)
CAM_PATH = "/World/rospider/depth_cam_frame/depth_camera"
cam_prim = UsdGeom.Camera.Define(stage, CAM_PATH)
UsdGeom.Xformable(cam_prim).AddRotateXOp().Set(180.0)
h_ap = 20.955
focal = (h_ap / 2.0) / math.tan(math.radians(CAM_HFOV_DEG / 2.0))
cam_prim.CreateHorizontalApertureAttr(h_ap)
cam_prim.CreateVerticalApertureAttr(h_ap * CAM_H / CAM_W)
cam_prim.CreateFocalLengthAttr(focal)
cam_prim.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))

robot = world.scene.add(SingleArticulation(prim_path="/World/rospider/base_footprint", name="rospider"))
wrist = Camera(prim_path=CAM_PATH, resolution=(CAM_W, CAM_H))
overview = Camera(prim_path="/World/overview_cam", resolution=(960, 600))

world.reset()
robot.set_world_pose(position=np.array([0.0, 0.0, SPAWN_Z]))
wrist.initialize()
overview.initialize()
wrist.add_distance_to_image_plane_to_frame()
from isaacsim.core.utils.viewports import set_camera_view
set_camera_view(eye=np.array([0.9, -1.1, 0.7]), target=np.array([0.25, 0.0, 0.1]), camera_prim_path="/World/overview_cam")

from isaacsim.core.utils.types import ArticulationAction
dof = list(robot.dof_names)
arm_idx = np.array([dof.index(n) for n in ARM_POSE_DEG])
arm_goal = np.radians(list(ARM_POSE_DEG.values()))
ctrl = robot.get_articulation_controller()
RAMP_STEPS = 360   # 3초에 걸쳐 천천히 이동. 목표를 한 번에 주면 팔 반동으로 로봇이 뒤집힌다.
for i in range(RAMP_STEPS + 240):
    a = min(1.0, (i + 1) / RAMP_STEPS)
    ctrl.apply_action(ArticulationAction(joint_positions=a * arm_goal, joint_indices=arm_idx))
    world.step(render=True)

xf = UsdGeom.Xformable(stage.GetPrimAtPath("/World/rospider/depth_cam_frame")).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
r = xf.ExtractRotationMatrix()
print("CAM frame pos:", [round(v, 4) for v in xf.ExtractTranslation()], flush=True)
print("CAM frame +X world:", [round(v, 3) for v in r.GetRow(0)], flush=True)
print("CAM frame +Y world:", [round(v, 3) for v in r.GetRow(1)], flush=True)
print("CAM frame +Z world:", [round(v, 3) for v in r.GetRow(2)], flush=True)
for n in ("end_effector_link", "link5", "base_link"):
    t = UsdGeom.Xformable(stage.GetPrimAtPath(f"/World/rospider/{n}")).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
    print(f"CAM {n} pos:", [round(v, 4) for v in t], flush=True)
print("CAM base pose:", robot.get_world_pose(), flush=True)
q = robot.get_joint_positions()
print("CAM arm deg:", {n: round(float(np.degrees(q[dof.index(n)])), 1) for n in ARM_POSE_DEG}, flush=True)

rgb = wrist.get_rgba()[:, :, :3]
depth = wrist.get_depth()
Image.fromarray(rgb).save(os.path.join(OUT, "wrist_rgb.png"))
Image.fromarray(overview.get_rgba()[:, :, :3]).save(os.path.join(OUT, "overview.png"))
np.save(os.path.join(OUT, "wrist_depth_m.npy"), depth)
valid = np.isfinite(depth) & (depth >= DEPTH_MIN) & (depth <= DEPTH_MAX)
vis = np.zeros(depth.shape, dtype=np.uint8)
vis[valid] = (255 * (1.0 - (depth[valid] - DEPTH_MIN) / (DEPTH_MAX - DEPTH_MIN))).astype(np.uint8)
Image.fromarray(vis).save(os.path.join(OUT, "wrist_depth_vis.png"))
fin = depth[np.isfinite(depth)]
print("CAM rgb:", rgb.shape, rgb.dtype, "mean", round(float(rgb.mean()), 1), flush=True)
print("CAM depth:", depth.shape, depth.dtype, "min", round(float(fin.min()), 3), "max", round(float(fin.max()), 3),
      "valid(0.3~3m) %", round(100.0 * valid.mean(), 1), "<0.3m %", round(100.0 * (depth < DEPTH_MIN).mean(), 1), flush=True)
print("CAM saved to", OUT, flush=True)
app.close()
