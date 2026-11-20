"""용접 장면: ㄴ자 판 + 용접선(seam_line) + 용접봉(weld_stick, weld_tip) (Isaac Sim 5.1 standalone)

/World/WeldJoint 아래에 ㄴ자 판, 받침, 빨간 seam_line을 만들고,
집게를 끄고, 로봇의 end_effector_link 아래에 인두기 모양 weld_stick과 weld_tip을 붙인다 (실행 중인 stage에만. USD 파일은 안 바뀜).

실행:
    source env_isaacsim51/bin/activate
    python scripts/weld_scene.py                                   # 창으로 보기
    OMNI_KIT_ACCEPT_EULA=YES python scripts/weld_scene.py --headless   # 확인 값 출력 + out/weld_scene/overview.png 저장
    python scripts/weld_scene.py --seam-z 0.15        # 용접선 높이만 바꿔서 보기 (받침이 같이 높아짐)
    python scripts/weld_scene.py --stand-height 0.14  # 받침 높이로 주기 (용접선 높이 = 받침 + 판 두께)

아래 상수 중 SEAM_START, SEAM_END, WELD_TIP_OFFSET은 scripts/check_ik_reach.py가 읽는다.
그 세 개는 계산식 없이 숫자 튜플로만 적을 것.
"""
import argparse
import os

import numpy as np

# ---------------- 용접 장면 상수 ----------------
# 판 크기 (정해진 값)
PLATE_LENGTH = 0.8    # 용접선 방향 판 길이 (m). 용접선은 이 가운데 일부
PLATE_WIDTH = 0.15    # 바닥판 폭 (m)
PLATE_HEIGHT = 0.3    # 세운 판 높이 (m)
PLATE_THICKNESS = 0.01   # 가정: 판 두께 (m)
PLATE_COLOR = (0.2, 0.2, 0.2)   # 진한 회색
SEAM_COLOR = (0.9, 0.05, 0.05)  # 빨강

# 용접선 (world, m). 판 안쪽 모서리. 바닥판은 이 선에서 로봇 쪽(-x)으로, 세운 판은 이 선에서 위로 선다.
# 길이 40cm. x는 로봇(원점, +x를 봄)의 앞다리가 바닥판에 안 올라가는 가장 가까운 자리로 잡음 (시뮬에서 잰 다리 메시 앞 끝 x 0.225 + 여유 0.5cm + 바닥판 폭 0.15)
SEAM_START = (0.38, -0.20, 0.05)   # 가정: 높이 5cm
SEAM_END = (0.38, 0.20, 0.05)      # 가정: 높이 5cm

# 인두기 모양 용접봉 (weld_iron). 집게를 빼고 joint5 혼(link5)에 M3x10 나사로 붙인다. 공구 축은 link5 +z (= end_effector_link +z).
# 혼 윗면은 원래 집게(gripper_link)가 붙던 자리: link5 기준 z 3.5mm = end_effector_link 기준 z -76.5mm (URDF gripper_joint, end_effector_joint)
HORN_FACE_Z = -0.0765                # end_effector_link 기준 혼 윗면 z (m)
# 혼 쪽부터 끝까지 (이름, 지름 m, 길이 m). 전체 길이 110mm (정해진 값). 지름은 가정 (3D 프린트로 안 부러질 정도)
WELD_IRON_PARTS = (
    ("nut", 0.020, 0.006),      # 혼(지름 약 19mm)을 덮는 너트 모양 받침
    ("barrel", 0.012, 0.040),   # 굵은 원통
    ("sleeve", 0.006, 0.050),   # 가는 관
    ("tip", 0.006, 0.014),      # 뾰족한 끝 (원뿔, 밑면 지름 6mm)
)
WELD_IRON_LENGTH = 0.110
WELD_TIP_OFFSET = (0.0, 0.0, 0.0335)   # end_effector_link 기준 weld_tip 위치 (m) = HORN_FACE_Z + 0.110
# 집게 링크 (URDF 기준). 용접 장면에서는 꺼 둔다
GRIPPER_LINKS = ("gripper_link", "r_link", "l_link", "l_in_link", "l_out_link", "r_in_link", "r_out_link")
# ------------------------------------------------

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# 걷기 스크립트(rospider_wasd.py)와 같은 서보 게인. USD 드라이브 단위는 degree 기준
KP, KD, MAX_TORQUE, MAX_VEL_DEG = 1.0, 0.02, 2.0, 400.0
SPAWN_Z = 0.17
# 팔 자세 (도). joint2~4는 축이 -y라서 음수가 앞으로 숙이는 방향. 0이면 팔이 수직으로 선다.
ARM_POSE_DEG = {"joint1": 0.0, "joint2": -45.0, "joint3": -45.0, "joint4": -30.0, "joint5": 0.0}
LEG_TAGS = ("_LF", "_LM", "_LR", "_RF", "_RM", "_RR")

assert abs(sum(l for _, _, l in WELD_IRON_PARTS) - WELD_IRON_LENGTH) < 1e-9, "WELD_IRON_PARTS 길이 합이 110mm가 아님"
assert abs(WELD_TIP_OFFSET[2] - (HORN_FACE_Z + WELD_IRON_LENGTH)) < 1e-9 and WELD_TIP_OFFSET[:2] == (0.0, 0.0), "WELD_TIP_OFFSET이 인두기 끝과 다름"
assert SEAM_START[0] == SEAM_END[0] and SEAM_START[2] == SEAM_END[2], "이 스크립트는 y 방향 수평 용접선만 만든다"
assert abs(SEAM_END[1] - SEAM_START[1]) <= PLATE_LENGTH + 1e-9, "용접선이 판보다 김"


def set_seam_z(z):
    """용접선 높이를 바꾼다 (SEAM_START, SEAM_END의 z). 받침은 build_weld_scene이 이 높이에 맞춰 만든다"""
    global SEAM_START, SEAM_END
    if z < PLATE_THICKNESS - 1e-9:
        raise ValueError(f"용접선 높이는 판 두께({PLATE_THICKNESS}m)보다 낮을 수 없음")
    SEAM_START = (SEAM_START[0], SEAM_START[1], float(z))
    SEAM_END = (SEAM_END[0], SEAM_END[1], float(z))


def build_weld_scene(stage):
    """/World/WeldJoint 아래에 ㄴ자 판, 받침, seam_line을 만든다. SimulationApp이 뜬 뒤에 부를 것"""
    from pxr import Gf, UsdGeom, UsdPhysics

    def box(path, lo, hi, color):
        lo, hi = np.array(lo, dtype=float), np.array(hi, dtype=float)
        cube = UsdGeom.Cube.Define(stage, path)
        cube.CreateSizeAttr(1.0)
        xf = UsdGeom.Xformable(cube)
        xf.AddTranslateOp().Set(Gf.Vec3d(*((lo + hi) / 2.0).tolist()))
        xf.AddScaleOp().Set(Gf.Vec3f(*(hi - lo).tolist()))
        cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())

    sx, sz = SEAM_START[0], SEAM_START[2]
    s0, s1 = min(SEAM_START[1], SEAM_END[1]), max(SEAM_START[1], SEAM_END[1])
    y0, y1 = (s0 + s1) / 2.0 - PLATE_LENGTH / 2.0, (s0 + s1) / 2.0 + PLATE_LENGTH / 2.0
    T = PLATE_THICKNESS
    UsdGeom.Xform.Define(stage, "/World/WeldJoint")
    box("/World/WeldJoint/base_plate", (sx - PLATE_WIDTH, y0, sz - T), (sx, y1, sz), PLATE_COLOR)
    box("/World/WeldJoint/wall_plate", (sx, y0, sz - T), (sx + T, y1, sz - T + PLATE_HEIGHT), PLATE_COLOR)
    if sz - T > 1e-6:
        # 가정: 용접선 높이를 맞추려고 판 밑에 받침을 둠
        box("/World/WeldJoint/stand", (sx - PLATE_WIDTH, y0, 0.0), (sx + T, y1, sz - T), (0.45, 0.45, 0.45))
    seam = UsdGeom.Cylinder.Define(stage, "/World/WeldJoint/seam_line")   # 보이기만 하는 선 (충돌 없음)
    seam.CreateAxisAttr("Y")
    seam.CreateRadiusAttr(0.002)
    seam.CreateHeightAttr(s1 - s0)
    UsdGeom.Xformable(seam).AddTranslateOp().Set(Gf.Vec3d(sx, (s0 + s1) / 2.0, sz))
    seam.CreateDisplayColorAttr([Gf.Vec3f(*SEAM_COLOR)])


def remove_gripper(stage, robot_root):
    """robot_root 아래 집게 링크와 그 링크에 붙은 관절을 끈다 (SetActive False). world.reset() 전에 부를 것. 반환: 끈 prim 경로"""
    from pxr import Usd, UsdPhysics

    links = [p for p in Usd.PrimRange(robot_root) if p.GetName() in GRIPPER_LINKS]
    link_paths = [p.GetPath() for p in links]
    joints = []
    for p in Usd.PrimRange(robot_root):
        if not p.IsA(UsdPhysics.Joint):
            continue
        j = UsdPhysics.Joint(p)
        targets = list(j.GetBody0Rel().GetTargets()) + list(j.GetBody1Rel().GetTargets())
        if any(t.HasPrefix(lp) for t in targets for lp in link_paths):
            joints.append(p)
    off = [p.GetPath().pathString for p in joints + links]
    for path in off:
        prim = stage.GetPrimAtPath(path)
        if prim.IsValid():
            prim.SetActive(False)
    return off


def attach_weld_stick(stage, ee_prim):
    """집게를 끄고, end_effector_link 아래에 인두기 모양 weld_stick과 끝점 weld_tip을 붙인다.
    보이기만 함 (충돌과 질량 없음). 반환: (stick 경로, tip 경로)"""
    from pxr import Gf, UsdGeom

    off = remove_gripper(stage, ee_prim.GetParent())
    print("[알림] 집게 끔:", [p.rsplit("/", 1)[-1] for p in off], flush=True)
    stick_path = ee_prim.GetPath().AppendChild("weld_stick").pathString
    tip_path = ee_prim.GetPath().AppendChild("weld_tip").pathString
    UsdGeom.Xform.Define(stage, stick_path)
    colors = {"nut": (0.75, 0.75, 0.78), "barrel": (0.85, 0.85, 0.88), "sleeve": (0.7, 0.7, 0.72), "tip": (0.55, 0.55, 0.58)}
    z = HORN_FACE_Z
    for name, dia, length in WELD_IRON_PARTS:
        path = f"{stick_path}/{name}"
        g = UsdGeom.Cone.Define(stage, path) if name == "tip" else UsdGeom.Cylinder.Define(stage, path)
        g.CreateAxisAttr("Z")
        g.CreateRadiusAttr(dia / 2.0)
        g.CreateHeightAttr(length)
        UsdGeom.Xformable(g).AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, z + length / 2.0))   # Cone은 +z가 뾰족한 쪽
        g.CreateDisplayColorAttr([Gf.Vec3f(*colors[name])])
        z += length
    tip = UsdGeom.Sphere.Define(stage, tip_path)   # 끝점 표시 (지름 2mm)
    tip.CreateRadiusAttr(0.001)
    UsdGeom.Xformable(tip).AddTranslateOp().Set(Gf.Vec3d(*WELD_TIP_OFFSET))
    tip.CreateDisplayColorAttr([Gf.Vec3f(1.0, 0.6, 0.0)])
    return stick_path, tip_path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("usd", nargs="?", default=os.path.join(ROOT, "usd51", "rospider.usd"))
    parser.add_argument("--headless", action="store_true", help="창 없이 실행하고 확인 값과 이미지를 저장한 뒤 종료")
    parser.add_argument("--out", default=os.path.join(ROOT, "out", "weld_scene"))
    g = parser.add_mutually_exclusive_group()
    g.add_argument("--seam-z", type=float, help="용접선 높이(m). 기본은 위 상수")
    g.add_argument("--stand-height", type=float, help="판 받침 높이(m). 용접선 높이 = 받침 높이 + 판 두께")
    args = parser.parse_args()
    if args.seam_z is not None:
        set_seam_z(args.seam_z)
    elif args.stand_height is not None:
        set_seam_z(args.stand_height + PLATE_THICKNESS)
    USD = os.path.abspath(args.usd)
    OUT = os.path.abspath(args.out)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": args.headless, "width": 1600, "height": 900})

    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=1.0 / 60.0)
    stage = omni.usd.get_context().get_stage()
    world.scene.add_default_ground_plane(static_friction=1.0, dynamic_friction=1.0, restitution=0.0)
    UsdLux.DomeLight.Define(stage, "/World/Dome").CreateIntensityAttr(1000.0)
    build_weld_scene(stage)

    add_reference_to_stage(USD, "/World/rospider")
    art_root = None
    ee = None
    for p in Usd.PrimRange(stage.GetPrimAtPath("/World/rospider")):
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            art_root = p.GetPath().pathString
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
    if art_root is None or ee is None:
        print("[중단] articulation root 또는 end_effector_link를 못 찾음:", USD, flush=True)
        app.close()
        raise SystemExit(1)
    STICK_PATH, TIP_PATH = attach_weld_stick(stage, ee)

    robot = world.scene.add(SingleArticulation(prim_path=art_root, name="rospider"))
    overview = None
    if args.headless:
        from isaacsim.sensors.camera import Camera

        overview = Camera(prim_path="/World/overview_cam", resolution=(960, 600))

    world.reset()
    robot.set_world_pose(position=np.array([0.0, 0.0, SPAWN_Z]))
    if overview is not None:
        from isaacsim.core.utils.viewports import set_camera_view

        overview.initialize()
        set_camera_view(eye=np.array([-0.35, -0.95, 0.55]), target=np.array([0.3, 0.0, 0.1]), camera_prim_path="/World/overview_cam")

    dof = list(robot.dof_names)
    arm_idx = np.array([dof.index(n) for n in ARM_POSE_DEG])
    arm_goal = np.radians(list(ARM_POSE_DEG.values()))
    ctrl = robot.get_articulation_controller()
    RAMP_STEPS = 360   # 3초에 걸쳐 천천히 이동. 목표를 한 번에 주면 팔 반동으로 로봇이 뒤집힌다.

    def world_pos(path):
        return np.array(UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())

    if not args.headless:
        print("창을 닫으면 종료", flush=True)
        i = 0
        world.play()
        while app.is_running():
            if world.is_playing():
                a = min(1.0, (i + 1) / RAMP_STEPS)
                ctrl.apply_action(ArticulationAction(joint_positions=a * arm_goal, joint_indices=arm_idx))
                i += 1
            world.step(render=True)
        app.close()
        return

    os.makedirs(OUT, exist_ok=True)
    tip_before = world_pos(TIP_PATH)
    for i in range(RAMP_STEPS + 240):
        a = min(1.0, (i + 1) / RAMP_STEPS)
        ctrl.apply_action(ArticulationAction(joint_positions=a * arm_goal, joint_indices=arm_idx))
        world.step(render=True)

    ee_w, tip_w = world_pos(ee.GetPath().pathString), world_pos(TIP_PATH)
    q = robot.get_joint_positions()
    print("WELD 용접선 높이:", SEAM_START[2], "m / 받침 높이:", round(SEAM_START[2] - PLATE_THICKNESS, 4), "m", flush=True)
    print("WELD weld_stick:", STICK_PATH, "/ weld_tip:", TIP_PATH, flush=True)
    print("WELD arm deg:", {n: round(float(np.degrees(q[dof.index(n)])), 1) for n in ARM_POSE_DEG}, flush=True)
    print("WELD base pose:", [round(float(v), 4) for v in robot.get_world_pose()[0]], flush=True)
    print("WELD end_effector_link world:", np.round(ee_w, 4).tolist(), flush=True)
    print("WELD weld_tip world:", np.round(tip_w, 4).tolist(), "(팔 움직이기 전:", np.round(tip_before, 4).tolist(), ")", flush=True)
    print("WELD end_effector_link → weld_tip 거리:", round(float(np.linalg.norm(tip_w - ee_w)), 4), "m (상수", round(float(np.linalg.norm(WELD_TIP_OFFSET)), 4), ")", flush=True)
    seam_a, seam_b = np.array(SEAM_START), np.array(SEAM_END)
    u = (seam_b - seam_a) / np.linalg.norm(seam_b - seam_a)
    t = float(np.clip((tip_w - seam_a) @ u, 0.0, np.linalg.norm(seam_b - seam_a)))
    print("WELD weld_tip에서 seam_line까지 거리:", round(float(np.linalg.norm(tip_w - (seam_a + t * u))), 4), "m", flush=True)
    # 다리 메시가 앞으로 가장 많이 나온 곳 (판을 얼마나 가까이 둘 수 있는지 볼 때 씀)
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    leg_x = max(bbox.ComputeWorldBound(p).ComputeAlignedRange().GetMax()[0]
                for p in stage.GetPrimAtPath("/World/rospider").GetChildren() if p.GetName().endswith(LEG_TAGS))
    print("WELD 다리 메시 앞 끝 x:", round(float(leg_x), 4), "/ 바닥판 로봇 쪽 끝 x:", round(SEAM_START[0] - PLATE_WIDTH, 4),
          "/ 간격:", round(SEAM_START[0] - PLATE_WIDTH - float(leg_x), 4), "m", flush=True)

    from PIL import Image

    Image.fromarray(overview.get_rgba()[:, :, :3]).save(os.path.join(OUT, "overview.png"))
    print("WELD saved to", OUT, flush=True)
    app.close()


if __name__ == "__main__":
    main()
