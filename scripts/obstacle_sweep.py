"""과속방지턱 / 구덩이 높이 스윕 테스트 (Isaac Sim 5.1 standalone, 기본 tripod 보행)

목적
    RL 정책 없이, rospider_wasd.py의 tripod 걸음(그대로 가져다 씀)으로 직진시키면서
    과속방지턱 높이, 구덩이 깊이/길이를 바꿔 가며 통과/실패를 기록한다.
    = 시뮬판 "기본 보행 한계". 이 한계보다 조금 높은 값이 RL 목표 높이 후보.

실행 (env_isaacsim51, ROS source 하지 말 것)
    cd ~/rospider
    source env_isaacsim51/bin/activate
    export OMNI_KIT_ACCEPT_EULA=YES
    # 전체 스윕 (headless)
    python scripts/obstacle_sweep.py rospider_urdf_ready/rospider/rospider.usd
    # 한 케이스만 화면으로 보기
    python scripts/obstacle_sweep.py rospider_urdf_ready/rospider/rospider.usd --gui --only bump:0.06
    python scripts/obstacle_sweep.py rospider_urdf_ready/rospider/rospider.usd --gui --only pit:0.04:0.25
    # 시도마다 질량 랜덤화 (기준 3.2kg에서 링크별 ±15%, base +-, base 무게중심 ±2cm. scripts/mass_rand.py)
    python scripts/obstacle_sweep.py rospider_urdf_ready/rospider/rospider.usd --mass-rand

결과
    out/obstacle_sweep/results.csv  (시도 1회당 1줄)
    out/obstacle_sweep/summary.csv  (케이스별 성공률)

주의
    - 걷는 로직(leg_targets, 게인 값)은 rospider_wasd.py에서 import해서 그대로 씀. 여기서 고치지 말 것.
    - 몸통 닿음은 접촉 센서가 아니라 "몸통 바닥 높이 - 지형 높이"로 추정함 (MIN_CLEAR 이하면 닿음 의심).
      몸통 바닥 = base_footprint + 0.1146m (URDF base_joint 0.1161 - 몸통 메시 아래 0.0015).
    - 이 스크립트는 Claude가 컨테이너에서 작성했고 Isaac Sim에서 아직 실행해 보지 않음 (미확인).
"""
import argparse
import csv
import importlib.util
import math
import os
import random
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mass_rand  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("rospider_wasd", REPO / "rospider_urdf_ready" / "rospider_wasd.py")
W = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(W)  # 모듈 맨 위에는 상수/함수 정의만 있어서 Isaac Sim을 띄우지 않음

# ---------------- 테스트 설정 ----------------
BUMP_HEIGHTS = [0.06, 0.08, 0.10, 0.12, 0.14]             # m (1차: 2~8cm 전부 통과)
BUMP_WIDTH = 0.40                                         # 진행 방향 폭 (m), 원호형 단면
PIT_DEPTHS = [0.05, 0.07, 0.09]                           # m (= 올린 바닥 두께, 1차: 2~5cm 전부 통과)
PIT_LENGTHS = [0.25, 0.50]                                # 진행 방향 길이 (m). 0.25=걸침, 0.50=완전 진입
TRIALS = 3                 # 케이스당 반복 횟수 (시작 위치/방향/걸음 위상을 조금씩 랜덤)
FRICTION = 0.8             # 지형 마찰 (실측 전 임시값)
OBST_X = 0.70              # 장애물 중심 x (m). 로봇은 x=0에서 출발
LANE_W = 1.2               # 장애물 폭 (y 방향, m)
TIMEOUT_S = 35.0           # 시도당 최대 시간
SETTLE_S = 1.5             # 출발 전 서 있는 시간
PASS_MARGIN = 0.35         # 장애물 끝 + 이만큼 지나가면 통과
MIN_CLEAR = 0.003          # 몸통-지형 간격이 이 값 이하면 "배 닿음 의심"
FLIP_UP_Z = 0.5            # 몸통 위쪽 벡터의 z가 이 값보다 작으면 뒤집힘
BODY_BOTTOM = 0.1146       # base_footprint 기준 몸통 바닥 높이 (m)
BODY_X = (-0.10, 0.0, 0.122)   # 몸통 앞뒤 샘플 위치 (base 기준, m)
FIX_FRAME_MASS = True      # 질량 없는 프레임 링크(1kg로 채워지는 문제)를 1e-4kg으로 고정
FRAME_LINKS = ["depth_cam_frame", "end_effector_link", "lidar_frame"]
SEED = 0
TARGET_MASS = 3.2          # 실물 무게 (kg, 제품 사양). None이면 URDF 질량 그대로
MASS_MODE = "scale"        # "scale": 모든 링크를 같은 비율로 키움(무게중심 유지)
                           # "body": 부족한 무게를 base_link에 전부 더함(배터리/보드가 몸통에 있다고 가정)


# ---------------- 지형 ----------------
def bump_profile(x, h, w):
    """원호형 과속방지턱 높이. x는 턱 시작점 기준 (0~w)."""
    if x <= 0.0 or x >= w:
        return 0.0
    r = (w * w / 4.0 + h * h) / (2.0 * h)
    d = x - w / 2.0
    return max(0.0, math.sqrt(max(0.0, r * r - d * d)) - (r - h))


def terrain_height(case, x):
    if case["type"] == "bump":
        return bump_profile(x - (OBST_X - case["w"] / 2.0), case["h"], case["w"])
    d, L = case["h"], case["w"]
    return 0.0 if abs(x - OBST_X) < L / 2.0 else d   # 구덩이: 바닥 전체가 d만큼 올라가 있고 구간만 비어 있음


def case_end_x(case):
    return OBST_X + case["w"] / 2.0


def case_name(case):
    if case["type"] == "bump":
        return f"bump_h{case['h'] * 100:.0f}cm_w{case['w'] * 100:.0f}cm"
    return f"pit_d{case['h'] * 100:.0f}cm_l{case['w'] * 100:.0f}cm"


def build_cases(only):
    if only:
        parts = only.split(":")
        if parts[0] == "bump":
            return [{"type": "bump", "h": float(parts[1]), "w": float(parts[2]) if len(parts) > 2 else BUMP_WIDTH}]
        if parts[0] == "pit":
            return [{"type": "pit", "h": float(parts[1]), "w": float(parts[2]) if len(parts) > 2 else PIT_LENGTHS[0]}]
        raise SystemExit("--only 형식: bump:높이[:폭] 또는 pit:깊이[:길이] (단위 m)")
    cases = [{"type": "bump", "h": h, "w": BUMP_WIDTH} for h in BUMP_HEIGHTS]
    cases += [{"type": "pit", "h": d, "w": L} for L in PIT_LENGTHS for d in PIT_DEPTHS]
    return cases


def quat_up_z(q):
    """(w,x,y,z) 쿼터니언 -> 몸통 위쪽 벡터의 월드 z 성분"""
    w, x, y, z = q
    return 1.0 - 2.0 * (x * x + y * y)


def quat_rpy(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def save_clip(frames, base):
    """프레임 목록 -> gif(항상), mp4(imageio가 있으면), 대표 사진 3장"""
    from PIL import Image
    base.parent.mkdir(parents=True, exist_ok=True)
    frames = [f for f in frames if f.ndim == 3 and f.mean() > 1.0]   # 첫 몇 장의 검은 화면 제외
    if not frames:
        print("[경고] 저장할 프레임이 없어 (전부 검은 화면):", base, flush=True)
        return
    small = [Image.fromarray(f).resize((640, 360)) for f in frames]
    small[0].save(str(base) + ".gif", save_all=True, append_images=small[1:], duration=67, loop=0, optimize=True)
    for tag, i in (("start", 0), ("mid", len(frames) // 2), ("end", len(frames) - 1)):
        Image.fromarray(frames[i]).save(f"{base}_{tag}.png")
    try:
        import imageio.v2 as imageio
        imageio.mimwrite(str(base) + ".mp4", frames, fps=15, quality=8, macro_block_size=8)
    except Exception as e:  # noqa: BLE001
        print("[알림] mp4는 못 만들어서 gif만 저장 (", type(e).__name__, ")", flush=True)
    print("[녹화] 저장:", str(base) + ".gif", f"({len(frames)}프레임)", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("usd", help="걷기용 USD (rospider_urdf_ready/rospider/rospider.usd)")
    ap.add_argument("--gui", action="store_true", help="화면 띄우기 (기본 headless)")
    ap.add_argument("--only", default="", help="한 케이스만: bump:0.06 / pit:0.04:0.25")
    ap.add_argument("--trials", type=int, default=TRIALS)
    ap.add_argument("--out", default=str(REPO / "out" / "obstacle_sweep"))
    ap.add_argument("--mass", type=float, default=TARGET_MASS, help="목표 총질량 kg (0이면 URDF 그대로)")
    ap.add_argument("--mass-mode", default=MASS_MODE, choices=["scale", "body"])
    ap.add_argument("--mass-rand", action="store_true",
                    help="시도마다 질량 랜덤화 (scripts/mass_rand.py 범위). --mass 적용 뒤 값을 기준으로 흔듦")
    ap.add_argument("--friction", type=float, default=None, help="지형 마찰 (기본 0.8)")
    ap.add_argument("--record", action="store_true", help="시도마다 영상(gif, 가능하면 mp4)과 사진 저장 (headless에서도 됨)")
    args = ap.parse_args()

    if not os.path.isfile(args.usd):
        print(f"[중단] USD 파일이 없어: {args.usd}")
        sys.exit(1)
    random.seed(SEED)
    global FRICTION
    if args.friction is not None:
        FRICTION = args.friction
    cases = build_cases(args.only)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": not args.gui, "width": 1600, "height": 900})

    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.api.materials import PhysicsMaterial
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=1.0 / 60.0)
    stage = omni.usd.get_context().get_stage()
    world.scene.add_default_ground_plane(
        z_position=0, name="default_ground_plane", prim_path="/World/defaultGroundPlane",
        static_friction=FRICTION, dynamic_friction=FRICTION, restitution=0.0,
    )
    UsdLux.DistantLight.Define(stage, "/World/DistantLight").CreateIntensityAttr(3000.0)
    mat = PhysicsMaterial(prim_path="/World/Physics_Materials/obstMat",
                          static_friction=FRICTION, dynamic_friction=FRICTION, restitution=0.0)
    mat_shade = UsdShade.Material(stage.GetPrimAtPath("/World/Physics_Materials/obstMat"))

    def bind_physics(prim):
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            mat_shade, UsdShade.Tokens.weakerThanDescendants, "physics")

    def add_box(path, cx, cz, sx, sz, color):
        cube = UsdGeom.Cube.Define(stage, path)
        cube.CreateSizeAttr(1.0)
        xf = UsdGeom.Xformable(cube)
        xf.AddTranslateOp().Set(Gf.Vec3d(cx, 0.0, cz))
        xf.AddScaleOp().Set(Gf.Vec3f(sx, LANE_W, sz))
        cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        bind_physics(cube.GetPrim())

    def add_bump_mesh(path, h, w, n=48):
        x0 = OBST_X - w / 2.0
        xs = [x0 + w * i / n for i in range(n + 1)]
        zs = [bump_profile(x - x0, h, w) for x in xs]
        y0, y1 = -LANE_W / 2.0, LANE_W / 2.0
        pts, idx, cnt = [], [], []
        for x, z in zip(xs, zs):          # 윗면: 단면 점마다 양쪽 끝 2개
            pts += [Gf.Vec3f(x, y0, z), Gf.Vec3f(x, y1, z)]
        for i in range(n):
            a, b = 2 * i, 2 * (i + 1)
            idx += [a, b, b + 1, a + 1]
            cnt.append(4)
        mesh = UsdGeom.Mesh.Define(stage, path)
        mesh.CreatePointsAttr(Vt.Vec3fArray(pts))
        mesh.CreateFaceVertexIndicesAttr(idx)
        mesh.CreateFaceVertexCountsAttr(cnt)
        mesh.CreateDisplayColorAttr([Gf.Vec3f(0.95, 0.76, 0.19)])
        mesh.CreateDoubleSidedAttr(True)
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("none")
        bind_physics(mesh.GetPrim())

    def build_obstacle(case):
        if stage.GetPrimAtPath("/World/Obstacle"):
            stage.RemovePrim("/World/Obstacle")
        UsdGeom.Xform.Define(stage, "/World/Obstacle")
        if case["type"] == "bump":
            add_bump_mesh("/World/Obstacle/bump", case["h"], case["w"])
        else:
            d, L = case["h"], case["w"]
            a, b = OBST_X - L / 2.0, OBST_X + L / 2.0
            start = -1.0
            end = b + 2.5
            add_box("/World/Obstacle/floor_before", (start + a) / 2.0, d / 2.0, a - start, d, (0.93, 0.69, 0.75))
            add_box("/World/Obstacle/floor_after", (b + end) / 2.0, d / 2.0, end - b, d, (0.93, 0.69, 0.75))

    # ---- 로봇 (rospider_wasd.py와 같은 준비 과정) ----
    add_reference_to_stage(args.usd, "/World/rospider")
    robot_prim = stage.GetPrimAtPath("/World/rospider")
    joints, anchored, mimic_prims, footprint, art_root = {}, [], [], None, None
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
        if FIX_FRAME_MASS and p.GetName() in FRAME_LINKS and p.HasAPI(UsdPhysics.RigidBodyAPI):
            m = UsdPhysics.MassAPI.Apply(p).GetMassAttr()
            if not m.Get():
                UsdPhysics.MassAPI(p).CreateMassAttr(1e-4)
                print(f"[알림] {p.GetName()} 질량 1e-4kg으로 고정 (안 하면 PhysX가 1kg으로 채움)")

    for p in mimic_prims:
        for s in list(p.GetAppliedSchemas()):
            if s.startswith("PhysxMimicJointAPI:"):
                p.RemoveAPI(PhysxSchema.PhysxMimicJointAPI, s.split(":", 1)[1])
    for n in W.GRIPPER_JOINTS:
        p = joints.pop(n, None)
        if p is not None:
            p.RemoveAPI(UsdPhysics.DriveAPI, "angular")
            p.SetTypeName("PhysicsFixedJoint")
    if anchored:
        if footprint is None:
            print("[중단] base_footprint를 못 찾았어. Moveable Base로 import한 USD를 써줘.")
            app.close()
            sys.exit(1)
        for p in anchored:
            p.SetActive(False)
        UsdPhysics.ArticulationRootAPI.Apply(footprint)
        pa = PhysxSchema.PhysxArticulationAPI.Apply(footprint)
        pa.CreateSolverPositionIterationCountAttr(32)
        pa.CreateSolverVelocityIterationCountAttr(1)
        pa.CreateEnabledSelfCollisionsAttr(False)
        mass = UsdPhysics.MassAPI(footprint).GetMassAttr()
        if not mass.Get():
            mass.Set(0.01)
        art_root = footprint.GetPath().pathString
    if art_root is None:
        print("[중단] articulation root를 못 찾았어:", args.usd)
        app.close()
        sys.exit(1)

    leg_names = [f"{seg}_{leg}_joint" for leg in W.LEGS for seg in ("coxa", "femur", "tibla")]
    missing = [n for n in leg_names if n not in joints]
    if missing:
        print("[중단] 관절을 못 찾았어:", missing)
        app.close()
        sys.exit(1)
    for n in leg_names:
        d = UsdPhysics.DriveAPI.Apply(joints[n], "angular")
        d.CreateTypeAttr("force")
        d.CreateStiffnessAttr(W.KP)
        d.CreateDampingAttr(W.KD)
        d.CreateMaxForceAttr(W.MAX_TORQUE)
        joints[n].CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(W.MAX_VEL_DEG)

    robot = world.scene.add(SingleArticulation(prim_path=art_root, name="rospider"))

    rec = {"cam": None, "ok": False, "init": False}
    if args.record:
        try:
            from isaacsim.sensors.camera import Camera
            UsdGeom.Camera.Define(stage, "/World/rec_cam")
            rec["cam"] = Camera(prim_path="/World/rec_cam", resolution=(960, 540))
            rec["ok"] = True
        except Exception as e:  # noqa: BLE001
            print("[경고] 녹화 카메라를 못 만들었어. 녹화 없이 진행:", e, flush=True)

    base_masses = {}

    def apply_mass():
        """physics view에서 링크 질량을 읽어 목표 총질량으로 맞춤. world.reset() 뒤마다 다시 적용."""
        view = robot._articulation_view
        m = np.array(view.get_body_masses()).reshape(-1).astype(np.float64)
        if "m0" not in base_masses:
            base_masses["m0"] = m.copy()
            base_masses["I0"] = np.array(view.get_body_inertias()).reshape(len(m), -1).astype(np.float64)
            base_masses["names"] = list(view.body_names)
        m0, I0, names = base_masses["m0"], base_masses["I0"], base_masses["names"]
        if not args.mass:
            base_masses["m_nom"], base_masses["I_nom"] = m0, I0
            return None
        total0 = float(m0.sum())
        if args.mass_mode == "scale":
            k = args.mass / total0
            m_new, I_new = m0 * k, I0 * k
        else:
            m_new, I_new = m0.copy(), I0.copy()
            i = names.index("base_link") if "base_link" in names else 0
            k = args.mass - total0 + m0[i]
            I_new[i] = I0[i] * (k / m0[i]) if m0[i] > 0 else I0[i]
            m_new[i] = k
        view.set_body_masses(m_new.reshape(1, -1).astype(np.float32))
        view.set_body_inertias(I_new.reshape(1, len(m_new), -1).astype(np.float32))
        base_masses["m_nom"], base_masses["I_nom"] = m_new, I_new
        return total0, float(np.array(view.get_body_masses()).sum())

    com_state = {"ok": True, "com0": None}

    def randomize_mass(rng):
        """시도마다 호출. 기준(m_nom) 대비 질량/관성/base 무게중심을 흔든다."""
        view = robot._articulation_view
        names = base_masses["names"]
        m, I, com, info = mass_rand.sample(base_masses["m_nom"], base_masses["I_nom"], names, rng)
        view.set_body_masses(m.reshape(1, -1).astype(np.float32))
        view.set_body_inertias(I.reshape(1, len(m), -1).astype(np.float32))
        info["com_applied"] = False
        if com_state["ok"]:
            # get/set_body_coms가 이 버전 view에 있는지, 런타임에 반영되는지는 미확인. 실패하면 질량만 흔듦
            try:
                ib = names.index("base_link") if "base_link" in names else 0
                pos, ori = view.get_body_coms()
                pos, ori = np.array(pos, dtype=np.float32), np.array(ori, dtype=np.float32)
                if com_state["com0"] is None:
                    com_state["com0"] = pos.copy()
                pos = com_state["com0"].copy()
                pos.reshape(-1, len(names), 3)[0, ib] += com.astype(np.float32)
                view.set_body_coms(positions=pos, orientations=ori)
                info["com_applied"] = True
            except Exception as e:  # noqa: BLE001
                print("[경고] base_link 무게중심 랜덤화 실패, 질량만 흔듦:", e, flush=True)
                com_state["ok"] = False
        info["total_kg"] = float(np.array(view.get_body_masses()).sum())
        return info
    print("articulation root:", art_root)

    set_camera_view = None
    if args.gui:
        from isaacsim.core.utils.viewports import set_camera_view

    out_dir = Path(args.out) / (f"m{args.mass:g}_{args.mass_mode}_f{FRICTION:g}" if args.mass else f"urdf_f{FRICTION:g}")
    if args.mass_rand:
        out_dir = out_dir.with_name(out_dir.name + "_mrand")
    mrng = np.random.default_rng(SEED)
    out_dir.mkdir(parents=True, exist_ok=True)
    rows = []
    dt = 1.0 / 60.0   # world.step 1번 = rendering_dt(1/60s), wasd와 같은 기준

    for case in cases:
        world.stop()
        build_obstacle(case)
        world.reset()
        world.play()
        mres = apply_mass()
        if rec["ok"] and not rec["init"]:
            try:
                rec["cam"].initialize()
                rec["init"] = True
            except Exception as e:  # noqa: BLE001
                print("[경고] 녹화 카메라 초기화 실패. 녹화 없이 진행:", e, flush=True)
                rec["ok"] = False
        if mres and case is cases[0]:
            print(f"[알림] 총질량 {mres[0]:.2f}kg -> {mres[1]:.2f}kg ({args.mass_mode})", flush=True)
        dof = list(robot.dof_names)
        leg_idx = np.array([dof.index(n) for n in leg_names])
        base_h = case["h"] if case["type"] == "pit" else 0.0

        for t in range(args.trials):
            minfo = randomize_mass(mrng) if args.mass_rand else None
            # ---- 시작 자세 ----
            x0 = random.uniform(-0.05, 0.05)
            y0 = random.uniform(-0.05, 0.05)
            yaw0 = math.radians(random.uniform(-3.0, 3.0))
            quat = np.array([math.cos(yaw0 / 2), 0.0, 0.0, math.sin(yaw0 / 2)])
            robot.set_world_pose(position=np.array([x0, y0, W.SPAWN_Z + base_h]), orientation=quat)
            robot.set_joint_positions(np.zeros(robot.num_dof))
            robot.set_joint_velocities(np.zeros(robot.num_dof))
            robot.set_linear_velocity(np.zeros(3))
            robot.set_angular_velocity(np.zeros(3))
            q = np.zeros(len(leg_names))
            phase = random.random()

            def step_once(vx):
                nonlocal phase, q
                if vx > 0:
                    phase = (phase + W.GAIT_HZ * dt) % 1.0
                tg = W.leg_targets(phase, vx, 0.0)
                des = np.array([tg[l][k] for l in W.LEGS for k in range(3)])
                q += W.SMOOTH * (des - q)
                robot.get_articulation_controller().apply_action(
                    ArticulationAction(joint_positions=q, joint_indices=leg_idx))
                world.step(render=True)   # render=False면 물리 1스텝만 가서 시간 기준이 달라짐

            for _ in range(int(SETTLE_S / dt)):
                step_once(0.0)
            pos, _ = robot.get_world_pose()
            stand_clear = float(pos[2]) + BODY_BOTTOM - base_h

            # ---- 직진 ----
            result, reason = "fail", "시간초과(멈춤)"
            min_clear, max_roll, max_pitch, max_abs_y = 9.9, 0.0, 0.0, 0.0
            frames = []
            elapsed = 0.0
            while elapsed < TIMEOUT_S and app.is_running():
                step_once(1.0)
                elapsed += dt
                pos, ori = robot.get_world_pose()
                px, py, pz = float(pos[0]), float(pos[1]), float(pos[2])
                roll, pitch, yaw = quat_rpy(ori)
                max_roll = max(max_roll, abs(math.degrees(roll)))
                max_pitch = max(max_pitch, abs(math.degrees(pitch)))
                max_abs_y = max(max_abs_y, abs(py))
                c, s = math.cos(yaw), math.sin(yaw)
                for bx in BODY_X:
                    tx = px + c * bx
                    min_clear = min(min_clear, pz + BODY_BOTTOM - terrain_height(case, tx))
                if set_camera_view is not None:
                    set_camera_view(eye=np.array([px - 0.6, py - 0.9, pz + 0.5]), target=np.array([px, py, pz]))
                if rec["ok"] and rec["init"]:
                    nstep = int(round(elapsed / dt))
                    if nstep % 4 == 0:
                        try:
                            # 1차 녹화에서 set_camera_view가 Camera 센서 축과 안 맞아 바닥 아래를 찍었음.
                            # Camera.set_world_pose(camera_axes="world": +X 앞, +Z 위)로 직접 방향을 줌.
                            eye = np.array([px - 0.45, py - 0.75, pz + 0.45])
                            tgt = np.array([px + 0.10, py, pz + 0.05])
                            d = tgt - eye
                            yaw = math.atan2(d[1], d[0])
                            pit = math.atan2(-d[2], math.hypot(d[0], d[1]))
                            cz, sz, cy, sy = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pit / 2), math.sin(pit / 2)
                            rec["cam"].set_world_pose(position=eye, orientation=np.array([cz * cy, -sz * sy, cz * sy, sz * cy]),
                                                      camera_axes="world")
                            img = rec["cam"].get_rgba()
                            if img is not None and getattr(img, "size", 0) > 0:
                                frames.append(np.array(img[:, :, :3], dtype=np.uint8))
                        except Exception as e:  # noqa: BLE001
                            print("[경고] 프레임 저장 실패, 녹화 중단:", e, flush=True)
                            rec["ok"] = False
                if quat_up_z(ori) < FLIP_UP_Z:
                    reason = "뒤집힘"
                    break
                if abs(py) > LANE_W / 2.0:
                    reason = "옆으로 벗어남"
                    break
                if px > case_end_x(case) + PASS_MARGIN:
                    result, reason = "pass", ""
                    break
            if result == "pass" and min_clear <= MIN_CLEAR:
                reason = "통과했지만 배 닿음 의심"
            row = {
                "case": case_name(case), "type": case["type"],
                "h_or_depth_cm": round(case["h"] * 100, 1), "w_or_len_cm": round(case["w"] * 100, 1),
                "trial": t + 1, "result": result, "reason": reason, "time_s": round(elapsed, 2),
                "stand_clear_cm": round(stand_clear * 100, 2), "min_body_clear_cm": round(min_clear * 100, 2),
                "max_roll_deg": round(max_roll, 1), "max_pitch_deg": round(max_pitch, 1),
                "max_abs_y_cm": round(max_abs_y * 100, 1),
                "mass_kg": round(minfo["total_kg"], 3) if minfo else (round(mres[1], 2) if mres else ""),
                "base_com_cm": (f"{minfo['com_dx']*100:+.1f},{minfo['com_dy']*100:+.1f},{minfo['com_dz']*100:+.1f}"
                                if minfo and minfo["com_applied"] else ""),
                "friction": FRICTION,
            }
            rows.append(row)
            if frames:
                save_clip(frames, out_dir / "video" / f"{row['case']}_f{FRICTION:g}_t{t + 1}_{result}")
            print(f"[{row['case']} #{t + 1}] {result} {reason} | {elapsed:.1f}s | "
                  f"서있을때 몸통높이 {row['stand_clear_cm']}cm, 최소 간격 {row['min_body_clear_cm']}cm, "
                  f"최대 pitch {row['max_pitch_deg']}°", flush=True)
            if not app.is_running():
                break
        if not app.is_running():
            break

    # ---- 저장 ----
    if rows:
        tag = ("_" + args.only.replace(":", "_").replace(".", "")) if args.only else ""
        with open(out_dir / f"results{tag}.csv", "w", newline="", encoding="utf-8") as f:
            wr = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            wr.writeheader()
            wr.writerows(rows)
        summary = {}
        for r in rows:
            s = summary.setdefault(r["case"], {"case": r["case"], "n": 0, "pass": 0, "belly": 0, "fails": {}})
            s["n"] += 1
            if r["result"] == "pass":
                s["pass"] += 1
                if r["reason"]:
                    s["belly"] += 1
            else:
                s["fails"][r["reason"]] = s["fails"].get(r["reason"], 0) + 1
        with open(out_dir / f"summary{tag}.csv", "w", newline="", encoding="utf-8") as f:
            wr = csv.writer(f)
            wr.writerow(["case", "성공률", "통과", "시도", "배닿음의심", "실패유형"])
            print("\n===== 요약 =====")
            for s in summary.values():
                rate = s["pass"] / s["n"]
                fails = ", ".join(f"{k} {v}" for k, v in s["fails"].items())
                wr.writerow([s["case"], f"{rate:.0%}", s["pass"], s["n"], s["belly"], fails])
                print(f"{s['case']:<24} {rate:>5.0%}  ({s['pass']}/{s['n']})  배닿음의심 {s['belly']}  {fails}")
        print("\n저장:", out_dir / "results.csv", "/", out_dir / "summary.csv")
    app.close()


if __name__ == "__main__":
    main()
