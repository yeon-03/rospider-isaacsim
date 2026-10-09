"""ROSpider WASD 조종 (Isaac Sim 5.1 standalone)

실행 (PowerShell):
    cd C:\\isaacsim-5.1
    .\\python.bat C:\\Users\\mison\\Downloads\\rospider_urdf_ready\\rospider_wasd.py [robot.usd 경로]

키: W/S 전진/후진, A/D 좌/우 회전. 먼저 뷰포트를 한 번 클릭해서 포커스를 줘.
로봇 USD는 URDF import 때 'Moveable Base' + 'Ignore Mimic'으로 만든 것이어야 해.
"""
import math
import sys

import numpy as np

# ---------------- 튜닝 값 ----------------
DEFAULT_USD = r"C:\Users\mison\Downloads\rospider_urdf_ready\rospider\rospider.usd"
USE_ENV = True        # 파란 격자 바닥 환경 (인터넷 필요). 실패하면 기본 바닥으로 대체
FOLLOW_CAM = False     # 카메라가 로봇을 따라감
SPAWN_Z = 0.17        # 시작 높이 (m)

# 계단 (로봇 앞쪽 +x 방향에 생김)
STAIRS = True
STAIR_N = 4           # 단 수
STAIR_H = 0.04        # 한 단 높이 (m).  4cm면 다리 들어올림 약 9.7cm 필요
STAIR_DEPTH = 0.30    # 한 단 깊이 (m)
STAIR_WIDTH = 1.2     # 폭 (m)
STAIR_START_X = 0.7   # 첫 단 시작 위치 (m)

# 경사로 (로봇 오른쪽 옆 길에 생김: 오른쪽으로 90도 돌아서 D로 회전 후 W로 올라가)
RAMP = True
RAMP_DEG = 8.0        # 경사 각도. 5 -> 10 -> 15로 올려봐
RAMP_LEN = 1.6        # 경사면 길이 (m)
RAMP_WIDTH = 1.2      # 폭 (m)
RAMP_Y = -1.6         # 옆으로 떨어진 거리 (m, 음수 = 오른쪽)
RAMP_START_X = 0.7    # 경사 시작 x (m)

GAIT_HZ = 1.2         # 걸음 주파수
COXA_AMP = 0.35       # 다리 앞뒤 스윙 (rad)
FEMUR_LIFT = 0.6      # 다리 들어올리기 (rad, +가 위). 0.45=6.7cm, 0.6=9.7cm, 0.8=14cm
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
    usd = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_USD
    import os

    if not os.path.isfile(usd):
        print(f"[중단] USD 파일이 없어: {usd}")
        print("       인자에 실제 파일 경로를 넣어줘. 예: .\\python.bat rospider_wasd.py \"C:\\...\\rospider.usd\"")
        sys.exit(1)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": False, "width": 1600, "height": 900})

    import carb
    import omni.appwindow
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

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

    robot = world.scene.add(SingleArticulation(prim_path=art_root, name="rospider"))
    world.reset()
    try:
        robot.set_world_pose(position=np.array([0.0, 0.0, SPAWN_Z]))
    except Exception as e:  # noqa: BLE001
        print("[경고] 시작 위치를 못 옮겼어:", e)
    dof = list(robot.dof_names)
    leg_idx = np.array([dof.index(n) for n in leg_names])

    # ---- 키보드 ----
    pressed = set()
    K = carb.input.KeyboardInput
    E = carb.input.KeyboardEventType
    keymap = {K.W: "W", K.A: "A", K.S: "S", K.D: "D"}

    def on_key(event, *args):
        if event.input in keymap:
            if event.type in (E.KEY_PRESS, E.KEY_REPEAT):
                pressed.add(keymap[event.input])
            elif event.type == E.KEY_RELEASE:
                pressed.discard(keymap[event.input])
        return True

    kb = omni.appwindow.get_default_app_window().get_keyboard()
    sub = carb.input.acquire_input_interface().subscribe_to_keyboard_events(kb, on_key)

    set_camera_view = None
    if FOLLOW_CAM:
        try:
            from isaacsim.core.utils.viewports import set_camera_view
        except Exception as e:  # noqa: BLE001
            print("[경고] 카메라 따라가기를 못 켰어:", e)

    print("조종: W/S 전진/후진, A/D 좌/우 회전 (뷰포트를 먼저 클릭)")
    dt = 1.0 / 60.0
    phase = 0.0
    q = np.zeros(len(leg_names))
    world.play()
    while app.is_running():
        vx = float("W" in pressed) - float("S" in pressed)
        wz = float("A" in pressed) - float("D" in pressed)
        if world.is_playing():
            if abs(vx) + abs(wz) > 0:
                phase = (phase + GAIT_HZ * dt) % 1.0
            tg = leg_targets(phase, vx, wz)
            des = np.array([tg[l][k] for l in LEGS for k in range(3)])
            q += SMOOTH * (des - q)
            robot.get_articulation_controller().apply_action(
                ArticulationAction(joint_positions=q, joint_indices=leg_idx)
            )
            if set_camera_view is not None:
                pos, _ = robot.get_world_pose()
                set_camera_view(eye=np.array(pos) + np.array([-0.9, -0.9, 0.6]), target=np.array(pos))
        world.step(render=True)

    sub = None  # noqa: F841
    app.close()


if __name__ == "__main__":
    main()
