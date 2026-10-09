"""ROSpider 자세 티칭: WASD 걷기 + 팔 joint1~4 키 조절 + 자세 저장/재생 (Isaac Sim 5.1 standalone)

rospider_urdf_ready/rospider_wasd.py를 복사해서 만든 것. 걷는 로직과 다리 게인은 원본 그대로.
충돌과 질량 설정은 건드리지 않는다. 용접선은 scripts/weld_scene.py의 SEAM_START/END를 쓴다.

실행:
    source env_isaacsim51/bin/activate
    python scripts/pose_teach.py                      # 조종하면서 자세 저장
    python scripts/pose_teach.py --replay             # out/poses.json의 자세를 차례로 재생
    python scripts/pose_teach.py --replay 접근 용접   # 고른 자세만

키 (뷰포트를 먼저 클릭):
    W/S 전진/후진, A/D 좌/우 회전
    1/2/3/4      조절할 팔 관절 선택 (joint1~joint4. joint5는 0도 고정)
    ↑/↓ 또는 U/J  선택한 관절 +/- (한 번에 STEP 도)
    ←/→          STEP 바꾸기 (0.5 / 1 / 2 / 5 도)
    F1/F2/F3     탐색/접근/용접 자세를 out/poses.json에 저장

창 없이 확인할 때:
    OMNI_KIT_ACCEPT_EULA=YES python scripts/pose_teach.py --headless --save-now 용접 -2.7 -91.7 -47.7 8.3
    OMNI_KIT_ACCEPT_EULA=YES python scripts/pose_teach.py --headless --replay
"""
import argparse
import datetime
import json
import math
import os
import sys

import numpy as np

sys.stdout.reconfigure(line_buffering=True)   # 출력을 파일로 돌려도 바로 보이게
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import weld_scene  # noqa: E402  (SEAM_START/END, 판과 용접봉 만드는 함수)

# ---------------- 튜닝 값 ----------------
DEFAULT_USD = os.path.join(ROOT, "rospider_urdf_ready", "rospider", "rospider.usd")
POSES_JSON = os.path.join(ROOT, "out", "poses.json")
USE_ENV = True        # 파란 격자 바닥 환경 (인터넷 필요). 실패하면 기본 바닥으로 대체
FOLLOW_CAM = False    # 카메라가 로봇을 따라감
SPAWN_Z = 0.17        # 시작 높이 (m)

# 계단, 경사로는 용접 장면과 겹치지 않게 끔 (값은 rospider_wasd.py와 같음)
STAIRS = False
STAIR_N = 4
STAIR_H = 0.04
STAIR_DEPTH = 0.30
STAIR_WIDTH = 1.2
STAIR_START_X = 0.7

RAMP = False
RAMP_DEG = 8.0
RAMP_LEN = 1.6
RAMP_WIDTH = 1.2
RAMP_Y = -1.6
RAMP_START_X = 0.7

GAIT_HZ = 1.2         # 걸음 주파수
COXA_AMP = 0.35       # 다리 앞뒤 스윙 (rad)
FEMUR_LIFT = 0.6      # 다리 들어올리기 (rad, +가 위)
TIBIA_LIFT = 0.3      # 종아리 (rad, +가 위)
SMOOTH = 0.25         # 프레임당 목표값 저역통과 (0~1)

# USD 드라이브 단위는 '도(degree)' 기준
KP = 1.0              # stiffness (N*m/deg)
KD = 0.02             # damping (N*m*s/deg)
MAX_TORQUE = 2.0      # N*m
MAX_VEL_DEG = 400.0   # deg/s

LEGS = ["LF", "LM", "LR", "RF", "RM", "RR"]
TRIPOD_A = {"LF", "RM", "LR"}
# URDF 검증 결과: coxa +각도는 왼쪽 다리는 뒤로, 오른쪽 다리는 앞으로 움직임.
# 그래서 '앞으로'가 왼쪽은 -, 오른쪽은 +.  (좌우에 같은 값을 넣으면 제자리 회전이 됨)
SIDE_SIGN = {"L": -1.0, "R": +1.0}
GRIPPER_JOINTS = ["r_joint", "l_joint", "r_in_joint", "r_out_joint", "l_in_joint", "l_out_joint"]

# ---- 팔 ----
ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4"]   # 키로 조절하는 관절
ARM_HOLD = ["joint5"]                                    # 0도로 잡아 두는 관절
STEPS_DEG = [0.5, 1.0, 2.0, 5.0]
STEP_DEFAULT = 2.0
ARM_SPEED_DEG = 30.0   # 목표까지 가는 속도 (도/초). 한 번에 주면 팔 반동으로 로봇이 뒤집힐 수 있음
POSE_KEYS = {"F1": "탐색", "F2": "접근", "F3": "용접"}

# ---- 손목 카메라: Aurora930 Pro 사양표 기준 (capture_rgbd.py와 같은 값) ----
CAM_W, CAM_H = 640, 400
CAM_HFOV_DEG = 74.0
CAM_H_APERTURE = 20.955
CAM_NAME = "depth_camera"


def leg_targets(phase, vx, wz):
    """phase 0~1, vx 전진(+)/후진(-), wz 좌회전(+)/우회전(-) -> {다리: (coxa, femur, tibia)}"""
    out = {}
    act = min(1.0, abs(vx) + abs(wz))
    for leg in LEGS:
        p = (phase + (0.0 if leg in TRIPOD_A else 0.5)) % 1.0
        side = leg[0]
        amp = (vx - wz) if side == "L" else (vx + wz)
        amp = max(-1.0, min(1.0, amp))
        if p < 0.5:  # 스윙: 발을 들어 뒤 -> 앞으로
            u = p / 0.5
            frac = -math.cos(math.pi * u)
            lift = math.sin(math.pi * u)
        else:        # 스탠스: 발이 땅에 닿은 채 앞 -> 뒤로 (몸이 앞으로 밀림)
            u = (p - 0.5) / 0.5
            frac = math.cos(math.pi * u)
            lift = 0.0
        out[leg] = (
            SIDE_SIGN[side] * COXA_AMP * amp * frac,
            FEMUR_LIFT * act * lift,
            TIBIA_LIFT * act * lift,
        )
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("usd", nargs="?", default=DEFAULT_USD)
    parser.add_argument("--poses", default=POSES_JSON)
    parser.add_argument("--replay", nargs="*", metavar="이름", help="저장된 자세를 차례로 재생 (이름을 안 주면 파일에 있는 순서대로 전부)")
    parser.add_argument("--save-now", nargs=5, metavar=("이름", "J1", "J2", "J3", "J4"), help="팔을 이 각도(도)로 보낸 뒤 그 자세를 저장하고 종료")
    parser.add_argument("--headless", action="store_true", help="창 없이 실행 (--replay나 --save-now와 같이 씀). 손목 카메라 이미지를 out/pose_teach/에 저장")
    args = parser.parse_args()
    usd = os.path.abspath(args.usd)
    if not os.path.isfile(usd):
        print(f"[중단] USD 파일이 없어: {usd}")
        sys.exit(1)
    if args.headless and args.replay is None and args.save_now is None:
        print("[중단] --headless는 --replay나 --save-now와 같이 써줘.")
        sys.exit(1)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": args.headless, "width": 1600, "height": 900})

    import carb
    import omni.appwindow
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=1.0 / 60.0)
    stage = omni.usd.get_context().get_stage()

    # ---- 바닥 / 조명 ----
    env_ok = False
    if USE_ENV:
        try:
            from isaacsim.storage.native import get_assets_root_path

            root = get_assets_root_path()
            add_reference_to_stage(root + "/Isaac/Environments/Grid/default_environment.usd", "/World/Environment")
            env_ok = True
        except Exception as e:  # noqa: BLE001
            print("[경고] 환경 에셋을 못 불러와서 기본 바닥을 써:", e)
    # 마찰 높은 충돌 바닥 (환경이 있으면 눈에는 안 보이게)
    world.scene.add_default_ground_plane(
        z_position=0, name="default_ground_plane", prim_path="/World/defaultGroundPlane",
        static_friction=1.0, dynamic_friction=1.0, restitution=0.0,
    )
    if env_ok:
        UsdGeom.Imageable(stage.GetPrimAtPath("/World/defaultGroundPlane")).MakeInvisible()
    else:
        light = UsdLux.DistantLight.Define(stage, "/World/DistantLight")
        light.CreateIntensityAttr(3000.0)

    # ---- 계단 ----
    if STAIRS:
        try:
            from isaacsim.core.api.materials import PhysicsMaterial
            from isaacsim.core.api.objects import FixedCuboid

            mat = PhysicsMaterial(
                prim_path="/World/Physics_Materials/stairMat",
                static_friction=1.0, dynamic_friction=1.0, restitution=0.0,
            )
            for i in range(STAIR_N):
                h = STAIR_H * (i + 1)
                depth = STAIR_DEPTH if i < STAIR_N - 1 else STAIR_DEPTH * 3  # 마지막은 넓은 단
                x0 = STAIR_START_X + STAIR_DEPTH * i
                world.scene.add(
                    FixedCuboid(
                        prim_path=f"/World/Stairs/step_{i}",
                        name=f"step_{i}",
                        position=np.array([x0 + depth / 2.0, 0.0, h / 2.0]),
                        scale=np.array([depth, STAIR_WIDTH, h]),
                        color=np.array([0.85, 0.85, 0.85]),
                        physics_material=mat,
                    )
                )
            print(f"[알림] 계단 {STAIR_N}단 생성 (높이 {STAIR_H * 100:.0f}cm씩, +x 방향, {STAIR_START_X}m 앞)")
        except Exception as e:  # noqa: BLE001
            print("[경고] 계단을 못 만들었어:", e)

    # ---- 경사로 ----
    if RAMP:
        try:
            from isaacsim.core.api.materials import PhysicsMaterial
            from isaacsim.core.api.objects import FixedCuboid

            th = math.radians(RAMP_DEG)
            t = 0.05  # 판 두께
            L = RAMP_LEN
            rmat = PhysicsMaterial(
                prim_path="/World/Physics_Materials/rampMat",
                static_friction=1.0, dynamic_friction=1.0, restitution=0.0,
            )
            cx = RAMP_START_X + (L / 2.0) * math.cos(th) + (t / 2.0) * math.sin(th)
            cz = (L / 2.0) * math.sin(th) - (t / 2.0) * math.cos(th)
            world.scene.add(
                FixedCuboid(
                    prim_path="/World/Ramp/slope",
                    name="ramp_slope",
                    position=np.array([cx, RAMP_Y, cz]),
                    orientation=np.array([math.cos(th / 2.0), 0.0, -math.sin(th / 2.0), 0.0]),
                    scale=np.array([L, RAMP_WIDTH, t]),
                    color=np.array([0.7, 0.8, 0.9]),
                    physics_material=rmat,
                )
            )
            top = L * math.sin(th)
            x_end = RAMP_START_X + L * math.cos(th)
            world.scene.add(
                FixedCuboid(
                    prim_path="/World/Ramp/platform",
                    name="ramp_platform",
                    position=np.array([x_end + 0.5, RAMP_Y, top / 2.0]),
                    scale=np.array([1.0, RAMP_WIDTH, top]),
                    color=np.array([0.7, 0.8, 0.9]),
                    physics_material=rmat,
                )
            )
            print(f"[알림] 경사로 {RAMP_DEG:.0f}도 생성 (y={RAMP_Y}m, 끝 높이 {top * 100:.0f}cm)")
        except Exception as e:  # noqa: BLE001
            print("[경고] 경사로를 못 만들었어:", e)

    # ---- 로봇 불러오기 + 검사 ----
    add_reference_to_stage(usd, "/World/rospider")
    robot_prim = stage.GetPrimAtPath("/World/rospider")
    try:
        robot_prim.Load()
    except Exception:  # noqa: BLE001
        pass
    art_root = None
    joints = {}
    anchored = []
    mimic_prims = []
    footprint = None
    for p in Usd.PrimRange(robot_prim, Usd.TraverseInstanceProxies()):
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            art_root = p.GetPath().pathString
        if p.IsA(UsdPhysics.FixedJoint):
            j = UsdPhysics.FixedJoint(p)
            if not j.GetBody0Rel().GetTargets() and j.GetBody1Rel().GetTargets():
                anchored.append(p)
        if p.IsA(UsdPhysics.RevoluteJoint):
            joints[p.GetName()] = p
            if any(s.startswith("PhysxMimicJointAPI") for s in p.GetAppliedSchemas()):
                mimic_prims.append(p)
        if p.GetName() == "base_footprint" and p.HasAPI(UsdPhysics.RigidBodyAPI):
            footprint = p

    # 집게의 mimic 조인트는 필요 없고 에러만 내서 제거 (Ignore Mimic과 같은 효과)
    if mimic_prims:
        try:
            from pxr import PhysxSchema

            for p in mimic_prims:
                for s in list(p.GetAppliedSchemas()):
                    if s.startswith("PhysxMimicJointAPI:"):
                        p.RemoveAPI(PhysxSchema.PhysxMimicJointAPI, s.split(":", 1)[1])
            print("[알림] mimic 조인트 제거:", [p.GetName() for p in mimic_prims])
        except Exception as e:  # noqa: BLE001
            print("[경고] mimic 제거 실패:", e)

    # 집게 관절은 걷기에 안 쓰고 드라이브도 없어서 덜렁거림 -> fixed joint로 바꿔서 0도 자세로 고정
    gripper_fixed = []
    for n in GRIPPER_JOINTS:
        p = joints.pop(n, None)
        if p is None:
            continue
        p.RemoveAPI(UsdPhysics.DriveAPI, "angular")
        p.SetTypeName("PhysicsFixedJoint")
        gripper_fixed.append(n)
    print("[알림] 집게 관절을 fixed joint로 바꿈:", gripper_fixed)

    if anchored:
        # Fixed Base로 import된 USD: 월드 고정 조인트를 끄고, 몸통을 articulation 루트로 지정
        print("[알림] 월드에 고정된 조인트를 꺼서 Moveable Base로 바꿀게:", [str(p.GetPath()) for p in anchored])
        if footprint is None:
            print("[중단] base_footprint를 못 찾았어. 'Moveable Base'로 다시 import한 USD를 써줘.")
            app.close()
            sys.exit(1)
        for p in anchored:
            p.SetActive(False)
        UsdPhysics.ArticulationRootAPI.Apply(footprint)
        try:
            from pxr import PhysxSchema

            pa = PhysxSchema.PhysxArticulationAPI.Apply(footprint)
            pa.CreateSolverPositionIterationCountAttr(32)
            pa.CreateSolverVelocityIterationCountAttr(1)
            pa.CreateEnabledSelfCollisionsAttr(False)
        except Exception as e:  # noqa: BLE001
            print("[경고] PhysxArticulationAPI 설정 실패:", e)
        mass = UsdPhysics.MassAPI(footprint).GetMassAttr()
        if not mass.Get():
            mass.Set(0.01)  # 질량 0인 루트 링크는 물리 엔진에서 문제가 될 수 있어서
        art_root = footprint.GetPath().pathString
    if art_root is None:
        print("[중단] ArticulationRootAPI가 붙은 prim을 못 찾았어. USD 경로를 확인해:", usd)
        app.close()
        sys.exit(1)
    print("articulation root:", art_root)

    leg_names = [f"{seg}_{leg}_joint" for leg in LEGS for seg in ("coxa", "femur", "tibla")]
    missing = [n for n in leg_names if n not in joints]
    if missing:
        print("[중단] 관절을 못 찾았어:", missing)
        app.close()
        sys.exit(1)

    # ---- 다리 서보 게인 ----
    for n in leg_names:
        p = joints[n]
        d = UsdPhysics.DriveAPI.Apply(p, "angular")
        d.CreateTypeAttr("force")
        d.CreateStiffnessAttr(KP)
        d.CreateDampingAttr(KD)
        d.CreateMaxForceAttr(MAX_TORQUE)
        p.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(MAX_VEL_DEG)

    # ---- 팔 서보 게인 (임시로 다리와 같은 값) ----
    arm_names = ARM_JOINTS + ARM_HOLD
    missing = [n for n in arm_names if n not in joints]
    if missing:
        print("[중단] 팔 관절을 못 찾았어:", missing)
        app.close()
        sys.exit(1)
    arm_limits = {}
    for n in arm_names:
        p = joints[n]
        d = UsdPhysics.DriveAPI.Apply(p, "angular")
        d.CreateTypeAttr("force")
        d.CreateStiffnessAttr(KP)
        d.CreateDampingAttr(KD)
        d.CreateMaxForceAttr(MAX_TORQUE)
        d.CreateTargetPositionAttr(0.0)
        p.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(MAX_VEL_DEG)
        j = UsdPhysics.RevoluteJoint(p)
        arm_limits[n] = (float(j.GetLowerLimitAttr().Get()), float(j.GetUpperLimitAttr().Get()))   # 도

    # ---- 용접 장면 + 용접봉 + 손목 카메라 (실행 중인 stage에만 만든다) ----
    weld_scene.build_weld_scene(stage)
    ee = frame = None
    for p in Usd.PrimRange(robot_prim, Usd.TraverseInstanceProxies()):
        if p.GetName() == "end_effector_link" and ee is None:
            ee = p
        if p.GetName() == "depth_cam_frame" and frame is None:
            frame = p
    if ee is not None:
        weld_scene.attach_weld_stick(stage, ee)
    cam_path = None
    if frame is not None:
        # depth_cam_frame은 ROS 광학 프레임(+Z 전방). USD 카메라는 -Z를 보고 +Y가 위라서 X축으로 180도 돌린다.
        cam_path = frame.GetPath().AppendChild(CAM_NAME).pathString
        cam_prim = UsdGeom.Camera.Define(stage, cam_path)
        UsdGeom.Xformable(cam_prim).AddRotateXOp().Set(180.0)
        cam_prim.CreateHorizontalApertureAttr(CAM_H_APERTURE)
        cam_prim.CreateVerticalApertureAttr(CAM_H_APERTURE * CAM_H / CAM_W)
        cam_prim.CreateFocalLengthAttr((CAM_H_APERTURE / 2.0) / math.tan(math.radians(CAM_HFOV_DEG / 2.0)))
        cam_prim.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))
    else:
        print("[경고] depth_cam_frame을 못 찾아서 손목 카메라를 못 만들었어.")

    robot = world.scene.add(SingleArticulation(prim_path=art_root, name="rospider"))
    world.reset()
    try:
        robot.set_world_pose(position=np.array([0.0, 0.0, SPAWN_Z]))
    except Exception as e:  # noqa: BLE001
        print("[경고] 시작 위치를 못 옮겼어:", e)
    dof = list(robot.dof_names)
    leg_idx = np.array([dof.index(n) for n in leg_names])
    arm_idx = np.array([dof.index(n) for n in ARM_JOINTS])
    hold_idx = np.array([dof.index(n) for n in ARM_HOLD])

    # ---- 손목 카메라 화면 ----
    sensor = None
    if cam_path and args.headless:
        from isaacsim.sensors.camera import Camera

        sensor = Camera(prim_path=cam_path, resolution=(CAM_W, CAM_H))
        sensor.initialize()
    elif cam_path:
        try:
            from omni.kit.viewport.utility import create_viewport_window

            create_viewport_window("손목 카메라 (rgb)", width=CAM_W, height=CAM_H + 40, position_x=40, position_y=120, camera_path=cam_path)
        except Exception as e:  # noqa: BLE001
            print("[경고] 카메라 창을 못 열었어. 뷰포트 왼쪽 위 카메라 메뉴에서", cam_path, "를 골라줘:", e)

    # ---- 화면 글자 ----
    hud = None
    if not args.headless:
        try:
            import omni.ui as ui

            hud_win = ui.Window("pose_teach", width=420, height=190)
            with hud_win.frame:
                hud = ui.Label("", alignment=ui.Alignment.LEFT_TOP, word_wrap=True)
        except Exception as e:  # noqa: BLE001
            print("[경고] 화면 글자 창을 못 열었어 (터미널 출력은 나옴):", e)

    seam_a, seam_b = np.array(weld_scene.SEAM_START, dtype=float), np.array(weld_scene.SEAM_END, dtype=float)
    fx = CAM_W * ((CAM_H_APERTURE / 2.0) / math.tan(math.radians(CAM_HFOV_DEG / 2.0))) / CAM_H_APERTURE   # 픽셀 단위 초점거리

    def project(pt):
        """world 점 -> (이미지 안에 있는지, [u, v] 또는 None). 가려짐은 안 본다"""
        T = UsdGeom.Xformable(stage.GetPrimAtPath(cam_path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        c = T.GetInverse().Transform(Gf.Vec3d(*[float(v) for v in pt]))
        if c[2] >= -1e-6:   # 카메라 뒤쪽
            return False, None
        u = CAM_W / 2.0 + fx * c[0] / -c[2]
        v = CAM_H / 2.0 - fx * c[1] / -c[2]
        return bool(0 <= u < CAM_W and 0 <= v < CAM_H), [round(u, 1), round(v, 1)]

    def measure(name, target_deg):
        qd = np.degrees(robot.get_joint_positions()[arm_idx])
        pos, quat = robot.get_world_pose()   # quat: w, x, y, z
        w, x, y, z = [float(v) for v in quat]
        rec = {"name": name}
        rec.update({n: round(float(v), 2) for n, v in zip(ARM_JOINTS, qd)})
        rec["joint_target_deg"] = {n: round(float(v), 2) for n, v in zip(ARM_JOINTS, target_deg)}
        rec["body_position"] = [round(float(v), 4) for v in pos]
        rec["body_orientation_wxyz"] = [round(v, 5) for v in (w, x, y, z)]
        rec["body_yaw_deg"] = round(math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))), 2)
        if cam_path:
            in_a, px_a = project(seam_a)
            in_b, px_b = project(seam_b)
            cam_pos = np.array(UsdGeom.Xformable(stage.GetPrimAtPath(cam_path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())
            rec.update({"seam_start_in_image": in_a, "seam_end_in_image": in_b, "seam_both_in_image": in_a and in_b,
                        "seam_start_px": px_a, "seam_end_px": px_b,
                        "cam_to_seam_mid_m": round(float(np.linalg.norm((seam_a + seam_b) / 2.0 - cam_pos)), 4)})
        rec["usd"] = os.path.relpath(usd, ROOT)
        rec["saved_at"] = datetime.datetime.now().isoformat(timespec="seconds")
        return rec

    def load_poses():
        if not os.path.isfile(args.poses):
            return []
        return json.load(open(args.poses, encoding="utf-8")).get("poses", [])

    def save_pose(name, target_deg):
        rec = measure(name, target_deg)
        poses = [p for p in load_poses() if p.get("name") != name] + [rec]
        os.makedirs(os.path.dirname(args.poses), exist_ok=True)
        json.dump({"poses": poses}, open(args.poses, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
        print(f"[저장] {name} -> {args.poses}")
        print("       ", json.dumps({k: v for k, v in rec.items() if k not in ("usd", "saved_at")}, ensure_ascii=False))
        return rec

    def save_image(name):
        if sensor is None:
            return
        from PIL import Image

        out = os.path.join(ROOT, "out", "pose_teach")
        os.makedirs(out, exist_ok=True)
        Image.fromarray(sensor.get_rgba()[:, :, :3]).save(os.path.join(out, f"{name}.png"))
        print(f"[저장] 손목 카메라 이미지 -> {os.path.join(out, name + '.png')}")

    # ---- 키보드 ----
    pressed = set()
    events = []   # 한 번 눌렀을 때 처리할 키
    K = carb.input.KeyboardInput
    E = carb.input.KeyboardEventType
    keymap = {K.W: "W", K.A: "A", K.S: "S", K.D: "D"}
    oncemap = {K.KEY_1: "1", K.KEY_2: "2", K.KEY_3: "3", K.KEY_4: "4", K.LEFT: "STEP-", K.RIGHT: "STEP+",
               K.F1: "F1", K.F2: "F2", K.F3: "F3"}
    repeatmap = {K.UP: "+", K.U: "+", K.DOWN: "-", K.J: "-"}

    def on_key(event, *a):
        if event.input in keymap:
            if event.type in (E.KEY_PRESS, E.KEY_REPEAT):
                pressed.add(keymap[event.input])
            elif event.type == E.KEY_RELEASE:
                pressed.discard(keymap[event.input])
        elif event.input in oncemap and event.type == E.KEY_PRESS:
            events.append(oncemap[event.input])
        elif event.input in repeatmap and event.type in (E.KEY_PRESS, E.KEY_REPEAT):
            events.append(repeatmap[event.input])
        return True

    sub = None
    win = omni.appwindow.get_default_app_window()
    if win is not None and not args.headless:
        sub = carb.input.acquire_input_interface().subscribe_to_keyboard_events(win.get_keyboard(), on_key)

    set_camera_view = None
    if FOLLOW_CAM:
        try:
            from isaacsim.core.utils.viewports import set_camera_view
        except Exception as e:  # noqa: BLE001
            print("[경고] 카메라 따라가기를 못 켰어:", e)

    # ---- 재생 / 한 번 저장 준비 ----
    queue = []   # [(이름, 목표 각도(도), 몸 위치 또는 None, 몸 방향 또는 None, 저장 여부)]
    if args.save_now:
        queue.append((args.save_now[0], [float(v) for v in args.save_now[1:]], None, None, True))
    elif args.replay is not None:
        saved = {p["name"]: p for p in load_poses()}
        names = args.replay or list(saved)
        for n in names:
            if n not in saved:
                print(f"[중단] {args.poses}에 '{n}' 자세가 없어. 있는 자세: {list(saved)}")
                app.close()
                sys.exit(1)
            p = saved[n]
            tgt = p.get("joint_target_deg") or {j: p[j] for j in ARM_JOINTS}
            queue.append((n, [float(tgt[j]) for j in ARM_JOINTS], p.get("body_position"), p.get("body_orientation_wxyz"), False))
        if not queue:
            print(f"[중단] {args.poses}에 저장된 자세가 없어.")
            app.close()
            sys.exit(1)

    def status(msg=""):
        qd = np.degrees(robot.get_joint_positions()[arm_idx])
        line = (f"선택 {ARM_JOINTS[sel]} | STEP {step:g}도 | 목표(도) " + " ".join(f"{n[-1]}:{v:7.1f}" for n, v in zip(ARM_JOINTS, arm_target))
                + " | 현재(도) " + " ".join(f"{n[-1]}:{v:7.1f}" for n, v in zip(ARM_JOINTS, qd)))
        print(line + (("  " + msg) if msg else ""))
        if hud is not None:
            hud.text = (f"선택: {ARM_JOINTS[sel]}    STEP: {step:g}도\n"
                        + "\n".join(f"{n}: 목표 {t:7.1f}   현재 {v:7.1f}" for n, t, v in zip(ARM_JOINTS, arm_target, qd))
                        + "\n1~4 선택, ↑/↓(U/J) 각도, ←/→ STEP, F1/F2/F3 탐색/접근/용접 저장" + (("\n" + msg) if msg else ""))

    print("조종: W/S 전진/후진, A/D 좌/우 회전 (뷰포트를 먼저 클릭)")
    print("팔: 1~4 관절 선택, ↑/↓(U/J) 각도, ←/→ STEP, F1/F2/F3 = 탐색/접근/용접 저장")
    dt = 1.0 / 60.0
    phase = 0.0
    q = np.zeros(len(leg_names))
    sel = 0
    step = STEP_DEFAULT
    arm_target = np.zeros(len(ARM_JOINTS))   # 도
    arm_cmd = np.zeros(len(ARM_JOINTS))      # 도. 실제로 보내는 값 (목표를 ARM_SPEED_DEG로 따라감)
    hold = 0          # 재생 중: 목표에 도착한 뒤 기다린 프레임 수
    job = None
    frames = 0
    world.play()
    status()
    while app.is_running():
        vx = float("W" in pressed) - float("S" in pressed)
        wz = float("A" in pressed) - float("D" in pressed)
        # ---- 키 처리 ----
        changed = False
        while events:
            ev = events.pop(0)
            if ev in "1234":
                sel = int(ev) - 1
            elif ev in ("+", "-"):
                lo, hi = arm_limits[ARM_JOINTS[sel]]
                arm_target[sel] = min(hi, max(lo, arm_target[sel] + (step if ev == "+" else -step)))
            elif ev in ("STEP-", "STEP+"):
                i = min(range(len(STEPS_DEG)), key=lambda k: abs(STEPS_DEG[k] - step))
                step = STEPS_DEG[max(0, min(len(STEPS_DEG) - 1, i + (1 if ev == "STEP+" else -1)))]
            elif ev in POSE_KEYS:
                save_pose(POSE_KEYS[ev], arm_target)
            changed = True
        if changed:
            status()
        # ---- 재생 / 한 번 저장 ----
        if job is None and queue and world.is_playing() and frames > 60:
            job = queue.pop(0)
            if job[2] is not None:
                robot.set_world_pose(position=np.array(job[2]), orientation=np.array(job[3]))
                robot.set_linear_velocity(np.zeros(3))
                robot.set_angular_velocity(np.zeros(3))
            arm_target[:] = [min(arm_limits[n][1], max(arm_limits[n][0], v)) for n, v in zip(ARM_JOINTS, job[1])]
            hold = 0
            print(f"[재생] {job[0]} 로 이동: {np.round(arm_target, 1).tolist()}")
        if world.is_playing():
            if abs(vx) + abs(wz) > 0:
                phase = (phase + GAIT_HZ * dt) % 1.0
            tg = leg_targets(phase, vx, wz)
            des = np.array([tg[l][k] for l in LEGS for k in range(3)])
            q += SMOOTH * (des - q)
            arm_cmd += np.clip(arm_target - arm_cmd, -ARM_SPEED_DEG * dt, ARM_SPEED_DEG * dt)
            ctrl = robot.get_articulation_controller()
            ctrl.apply_action(ArticulationAction(joint_positions=q, joint_indices=leg_idx))
            ctrl.apply_action(ArticulationAction(joint_positions=np.radians(arm_cmd), joint_indices=arm_idx))
            ctrl.apply_action(ArticulationAction(joint_positions=np.zeros(len(ARM_HOLD)), joint_indices=hold_idx))
            if set_camera_view is not None:
                pos, _ = robot.get_world_pose()
                set_camera_view(eye=np.array(pos) + np.array([-0.9, -0.9, 0.6]), target=np.array(pos))
            frames += 1
        world.step(render=True)
        if job is not None and np.abs(arm_target - arm_cmd).max() < 1e-6:
            hold += 1
            if hold == 120:   # 도착 후 2초
                name = job[0]
                if job[4]:
                    save_pose(name, arm_target)
                else:
                    now = measure(name, arm_target)
                    print(f"[재생] {name} 도착:", json.dumps({k: v for k, v in now.items() if k not in ("usd", "saved_at")}, ensure_ascii=False))
                status()
                save_image(name)
                job = None
                if not queue and args.headless:
                    break

    sub = None  # noqa: F841
    app.close()


if __name__ == "__main__":
    main()
