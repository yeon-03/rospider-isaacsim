#!/usr/bin/env python3
"""걸으면서 뎁스 카메라 + IMU 융합 판정을 기록한다. **isaac-shell 에서 돌린다.**

김송연의 센서 융합 데모(run_fusion_demo.py, Isaac Lab)에
강연경의 삼각 보행(rospider_wasd.py 의 leg_targets, Isaac Sim)을 넣은 것.
원본 두 파일은 건드리지 않고, 같은 폴더(tasks/sensor_fusion/)에 새 파일로 둔다.

run_fusion_demo.py 와 다른 점
-----------------------------
- 베이스가 **떠 있어야** 걸을 수 있다 → float USD 가 필요하다.
      python tasks/sensor_fusion/02_urdf_to_usd.py --no-fix-base
- 다리 게인은 rospider_wasd.py 값으로 맞춘다(그 값으로 계단/경사로 보행이 검증됨).
      KP 1.0 N*m/deg = 57.3 N*m/rad, KD 0.02 N*m*s/deg = 1.15 N*m*s/rad,
      최대 토크 2.0 N*m, 최대 속도 400 deg/s = 7.0 rad/s
  (--gains songyeon 이면 rospider_cfg.py 의 원래 값 20 / 1.0 / 3.4 / 6.0 을 쓴다.)
- 보행 제어는 rospider_wasd.py 처럼 60 Hz 로 넣는다(물리 120 Hz, 2스텝마다 1번).
- 정답 거리(d_true: 카메라 → 상자 앞면 수평거리)를 매 스텝 같이 기록한다.
  걸으면서 d_fused / d_naive / d_roi 가 d_true 를 얼마나 따라가는지 볼 수 있다.

조종 방법 두 가지
-----------------
(1) 스크립트 (--drive script, 헤드리스 기본): --plan 순서대로 자동으로 걷는다.
    결과가 매번 똑같아서 조건 비교/보고서용으로 좋다.
        --plan "stand:1,W:12"   1초 서 있다가 12초 전진
    키: W 전진, S 후진, A 좌회전, D 우회전, stand 정지.
(2) 키보드 (--drive keyboard, --gui 필요): 뷰포트를 클릭하고 WASD 로 직접 조종.

--stop_on fused  : 융합 판정이 DANGER 가 되면 그 자리에서 멈춘다(폐루프 시연).
--stop_on naive  : 뎁스 단독 판정으로 멈춘다(비교용 — 너무 일찍 멈추는지 볼 수 있다).

실행 예:
    # 처음 1회: 베이스가 떠 있는 USD 만들기
    python tasks/sensor_fusion/02_urdf_to_usd.py --no-fix-base

    # 상자 1.0 m 앞에서 출발, 전진하다가 융합 판정 DANGER 에서 정지
    python tasks/sensor_fusion/run_walk_fusion.py --start_dist 1.0 --stop_on fused --tag walk_fused

    # 같은 조건을 뎁스 단독으로 멈추게 해서 비교
    python tasks/sensor_fusion/run_walk_fusion.py --start_dist 1.0 --stop_on naive --tag walk_naive

    # 창 띄워서 키보드로 (호스트에서 xhost +local:root 먼저)
    python tasks/sensor_fusion/run_walk_fusion.py --gui --drive keyboard
    # 패널이 화면을 가리면: --panel none (터미널에만 출력), --panel separate (창 4개)

    # 계단 앞까지 걸어가기
    python tasks/sensor_fusion/run_walk_fusion.py --scene stairs --plan "stand:1,W:10" --tag walk_stairs

    # 연경 언니 계단을 올라갔다가 뒤로 내려오기 (녹화용, 카메라가 따라감)
    python tasks/sensor_fusion/run_walk_fusion.py --gui --scene walkway --follow_cam --panel none \
        --plan "stand:2,W:12,stand:1,S:12,stand:2" --tag walk_stairs_updown
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="RosPider 보행 + 뎁스/IMU 융합")
parser.add_argument("--usd", default="assets/usd/rospider_float.usd",
                    help="02_urdf_to_usd.py --no-fix-base 결과 (베이스가 떠 있어야 걷는다)")
parser.add_argument("--urdf", default="assets/rospider_description/rospider.urdf")
parser.add_argument("--scene", choices=["box", "stairs", "mixed", "walkway"], default="box",
                    help="box=빨간 상자(거리 실험), stairs/mixed=송연이 계단(5cm x 14cm, 좁음), "
                         "walkway=연경 언니 계단(4cm x 30cm, 4단) + 경사로 8도 — 걸어서 오르내리기용")
parser.add_argument("--stair_h", type=float, default=0.04, help="walkway 계단 한 단 높이 [m]")
parser.add_argument("--stair_n", type=int, default=4, help="walkway 계단 단 수")
parser.add_argument("--stair_depth", type=float, default=0.30, help="walkway 계단 한 단 깊이 [m]")
parser.add_argument("--ramp_deg", type=float, default=8.0, help="walkway 경사로 각도 [deg]")
parser.add_argument("--follow_cam", action="store_true",
                    help="화면 카메라가 로봇을 따라간다(녹화용). --gui 일 때만 의미가 있다")
parser.add_argument("--start_dist", type=float, default=1.0, help="출발할 때 카메라~상자 거리 [m] (box 씬)")
parser.add_argument("--obstacle_height", type=float, default=0.15)
parser.add_argument("--spawn_z", type=float, default=0.17,
                    help="루트(base_footprint) 시작 높이 [m]. rospider_wasd.py 의 SPAWN_Z 와 같다.")
parser.add_argument("--settle_seconds", type=float, default=1.5, help="떨어져서 자리 잡을 때까지 기다리는 시간")

parser.add_argument("--drive", choices=["script", "keyboard"], default=None,
                    help="기본: --gui 면 keyboard, 아니면 script")
parser.add_argument("--plan", default="stand:1,W:12",
                    help="스크립트 조종 순서. '키:초' 를 쉼표로. 키는 W/A/S/D/stand")
parser.add_argument("--stop_on", choices=["none", "fused", "naive", "roi"], default="none",
                    help="이 판정이 DANGER 가 되면 걷기를 멈춘다")
parser.add_argument("--max_seconds", type=float, default=30.0, help="스크립트 모드 최대 시간")

# 보행 (rospider_wasd.py 와 같은 기본값)
parser.add_argument("--gait_hz", type=float, default=1.2)
parser.add_argument("--coxa_amp", type=float, default=0.35)
parser.add_argument("--femur_lift", type=float, default=0.6)
parser.add_argument("--tibia_lift", type=float, default=0.3)
parser.add_argument("--smooth", type=float, default=0.25)
parser.add_argument("--gains", choices=["yeongyeong", "songyeon"], default="yeongyeong",
                    help="다리 게인. yeongyeong=보행 검증된 값, songyeon=rospider_cfg.py 원래 값")
parser.add_argument("--solver_iters", type=int, default=16,
                    help="PhysX 위치 반복 횟수. 걷기에는 rospider_cfg.py 기본(8)보다 높게")

parser.add_argument("--ignore_impact", action="store_true",
                    help="충격(STOP_IMPACT) 판정을 끈다. 걸을 때 발 착지 충격으로 자주 걸리면 켜자")
parser.add_argument("--floor_mode", choices=["estimated", "assumed_height"], default="estimated")
parser.add_argument("--cam_width", type=int, default=160)
parser.add_argument("--cam_height", type=int, default=120)
parser.add_argument("--no_rgb", action="store_true")
parser.add_argument("--log_every", type=int, default=6, help="몇 물리 스텝마다 융합/기록할지 (120 Hz 기준)")
parser.add_argument("--out", default="outputs/sensor_fusion")
parser.add_argument("--tag", default="walk")
parser.add_argument("--gui", action="store_true")
parser.add_argument("--panel", choices=["single", "separate", "none"], default="single",
                    help="GUI 패널 모양. single=숫자+이미지를 패널 하나에(기본), "
                         "separate=창 4개로 따로(송연이 데모 기본), none=패널 없이 터미널만")
parser.add_argument("--base_body", default="base_footprint")
parser.add_argument("--arm_body", default="link4")
parser.add_argument("--articulation_root", default=None)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

args_cli.enable_cameras = True
args_cli.headless = not args_cli.gui
if args_cli.drive is None:
    args_cli.drive = "keyboard" if args_cli.gui else "script"
if args_cli.drive == "keyboard" and not args_cli.gui:
    raise SystemExit("--drive keyboard 는 창이 있어야 한다. --gui 를 같이 주자.")

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import numpy as np  # noqa: E402
import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.scene import InteractiveScene  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from extrinsics import ArmCameraExtrinsics  # noqa: E402
from fusion import DANGER, DECISION_NAMES, FusionParams, fuse  # noqa: E402
from kit_exit import shutdown  # noqa: E402
from isaaclab.assets import AssetBaseCfg  # noqa: E402
from rospider_cfg import _add_step, build_scene_cfg  # noqa: E402


def add_walkway(cfg) -> None:
    """rospider_wasd.py(강연경)와 같은 계단 + 경사로를 씬에 붙인다.

    계단: +x 방향 0.7 m 앞에서 시작, 4단, 한 단 4 cm 높이 / 30 cm 깊이 / 폭 1.2 m, 마지막 단은 넓게.
    경사로: 오른쪽(y=-1.6 m) 옆길, 8도, 길이 1.6 m, 끝에 평평한 단.
    """
    n, h, depth, width, x0 = args_cli.stair_n, args_cli.stair_h, args_cli.stair_depth, 1.2, 0.7
    for i in range(n):
        hi = h * (i + 1)
        d = depth if i < n - 1 else depth * 3
        _add_step(cfg, f"walk_step_{i}", pos=(x0 + depth * i + d / 2, 0.0, hi / 2),
                  size=(d, width, hi), color=(0.85 - 0.08 * i, 0.82 - 0.12 * i, 0.78 - 0.14 * i))
    th = math.radians(args_cli.ramp_deg)
    L, t, y = 1.6, 0.05, -1.6
    cx = x0 + (L / 2) * math.cos(th) + (t / 2) * math.sin(th)
    cz = (L / 2) * math.sin(th) - (t / 2) * math.cos(th)
    cfg.walk_ramp = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/walk_ramp",
        spawn=sim_utils.CuboidCfg(
            size=(L, width, t),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.7, 0.8, 0.9)),
            collision_props=sim_utils.CollisionPropertiesCfg(),
        ),
        init_state=AssetBaseCfg.InitialStateCfg(
            pos=(cx, y, cz), rot=(math.cos(th / 2), 0.0, -math.sin(th / 2), 0.0)
        ),
    )
    top = L * math.sin(th)
    _add_step(cfg, "walk_ramp_top", pos=(x0 + L * math.cos(th) + 0.5, y, top / 2),
              size=(1.0, width, top), color=(0.7, 0.8, 0.9))


# --------------------------------------------------------------------------- 보행
# rospider_wasd.py (강연경) 의 leg_targets 를 그대로 옮겼다.
LEGS = ["LF", "LM", "LR", "RF", "RM", "RR"]
TRIPOD_A = {"LF", "RM", "LR"}
# URDF 검증 결과: coxa +각도는 왼쪽 다리는 뒤로, 오른쪽 다리는 앞으로.
SIDE_SIGN = {"L": -1.0, "R": +1.0}
LEG_JOINTS = [f"{seg}_{leg}_joint" for leg in LEGS for seg in ("coxa", "femur", "tibla")]


def leg_targets(phase: float, vx: float, wz: float) -> np.ndarray:
    """phase 0~1, vx 전진(+)/후진(-), wz 좌회전(+)/우회전(-) -> LEG_JOINTS 순서의 목표각 [rad]"""
    out = []
    act = min(1.0, abs(vx) + abs(wz))
    for leg in LEGS:
        p = (phase + (0.0 if leg in TRIPOD_A else 0.5)) % 1.0
        side = leg[0]
        amp = (vx - wz) if side == "L" else (vx + wz)
        amp = max(-1.0, min(1.0, amp))
        if p < 0.5:  # 스윙: 발을 들어 뒤 -> 앞
            u = p / 0.5
            frac = -math.cos(math.pi * u)
            lift = math.sin(math.pi * u)
        else:        # 스탠스: 발이 땅에 닿은 채 앞 -> 뒤
            u = (p - 0.5) / 0.5
            frac = math.cos(math.pi * u)
            lift = 0.0
        out += [
            SIDE_SIGN[side] * args_cli.coxa_amp * amp * frac,
            args_cli.femur_lift * act * lift,
            args_cli.tibia_lift * act * lift,
        ]
    return np.array(out, dtype=np.float32)


KEY_TO_CMD = {"W": (1.0, 0.0), "S": (-1.0, 0.0), "A": (0.0, 1.0), "D": (0.0, -1.0), "STAND": (0.0, 0.0)}


def parse_plan(text: str) -> list[tuple[str, float]]:
    plan = []
    for item in text.split(","):
        key, sec = item.split(":")
        key = key.strip().upper()
        if key not in KEY_TO_CMD:
            raise SystemExit(f"--plan 의 '{key}' 를 모르겠다. W/A/S/D/stand 중 하나")
        plan.append((key, float(sec)))
    return plan


def quat_to_yaw(q) -> float:
    w, x, y, z = (float(v) for v in q)
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


# --------------------------------------------------------------------------- 본체
def main() -> None:
    usd_path = Path(args_cli.usd)
    if not usd_path.exists():
        raise SystemExit(
            f"{usd_path} 가 없습니다. 베이스가 떠 있는 USD 를 먼저 만드세요:\n"
            "  python tasks/sensor_fusion/02_urdf_to_usd.py --no-fix-base"
        )
    urdf_path = Path(args_cli.urdf)
    if not urdf_path.exists():
        raise SystemExit(f"{urdf_path} 가 없습니다:\n  python tasks/sensor_fusion/01_xacro_to_urdf.py")

    out_dir = Path(args_cli.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=1 / 120, device=args_cli.device))
    scene_cfg = build_scene_cfg(
        usd_path=str(usd_path.resolve()),
        pitch_deg=0.0,
        obstacle_dist=args_cli.start_dist,
        obstacle_height=args_cli.obstacle_height,
        cam_width=args_cli.cam_width,
        cam_height=args_cli.cam_height,
        with_rgb=not args_cli.no_rgb,
        num_envs=1,
        debug_vis=False,
        scene="box" if args_cli.scene == "walkway" else args_cli.scene,
        base_body=args_cli.base_body,
        arm_body=args_cli.arm_body,
        articulation_root=args_cli.articulation_root,
    )
    if args_cli.scene == "walkway":
        # 빨간 상자와 뒷벽은 멀리 치우고 계단/경사로를 놓는다
        scene_cfg.obstacle.init_state.pos = (8.0, 3.0, args_cli.obstacle_height / 2)
        scene_cfg.backdrop.init_state.pos = (8.0, -3.0, 0.3)
        add_walkway(scene_cfg)

    # ---- 걷기용으로 로봇 설정을 덮어쓴다 (rospider_cfg.py 는 고치지 않는다) ----
    robot_cfg = scene_cfg.robot
    robot_cfg.init_state.pos = (0.0, 0.0, args_cli.spawn_z)
    robot_cfg.spawn.articulation_props.solver_position_iteration_count = args_cli.solver_iters
    legs = robot_cfg.actuators["legs"]
    if args_cli.gains == "yeongyeong":
        legs.stiffness = 1.0 * 180.0 / math.pi    # 57.3 N*m/rad
        legs.damping = 0.02 * 180.0 / math.pi     # 1.15 N*m*s/rad
        legs.effort_limit_sim = 2.0
        legs.velocity_limit_sim = 400.0 * math.pi / 180.0
    # 집게는 걷기에 안 쓰고 떨리기 쉬워서 단단히 잡는다(rospider_wasd.py 는 fixed joint 로 바꿨다).
    robot_cfg.actuators["gripper"].stiffness = 200.0
    robot_cfg.actuators["gripper"].damping = 20.0

    scene = InteractiveScene(scene_cfg)
    sim.reset()
    sim.set_camera_view(eye=[-0.9, -1.2, 0.8], target=[0.5, 0.0, 0.1])

    robot = scene["robot"]
    joint_names = list(robot.joint_names)
    missing = [n for n in LEG_JOINTS if n not in joint_names]
    if missing:
        raise SystemExit(f"다리 관절을 못 찾았다: {missing}\n조인트 목록: {joint_names}")
    leg_ids = [joint_names.index(n) for n in LEG_JOINTS]
    print(f"[다리 관절 18개] 인덱스 {leg_ids}")
    print(f"[게인] {args_cli.gains}: stiffness={legs.stiffness:.2f}, damping={legs.damping:.3f}, "
          f"effort={legs.effort_limit_sim}, vel={legs.velocity_limit_sim:.2f} rad/s")

    ext = ArmCameraExtrinsics(urdf_path)
    params = FusionParams(floor_mode=args_cli.floor_mode)
    if args_cli.ignore_impact:
        params.bump_acc_mps2 = float("inf")
    print(f"[임계값] DANGER<{params.d_danger_m} m, WARN<{params.d_warn_m} m, "
          f"기울기>{params.tilt_stop_deg}deg, 충격>{params.bump_acc_mps2} m/s^2")

    panel = None
    if args_cli.gui and args_cli.panel != "none":
        try:
            from ui_panel import FusionPanel  # noqa: PLC0415

            panel = FusionPanel(
                args_cli.cam_width,
                args_cli.cam_height,
                enable_control=False,
                separate_windows=args_cli.panel == "separate",
            )
        except Exception as exc:  # noqa: BLE001
            print(f"[GUI] 패널을 못 만들었다(시뮬은 계속 돈다): {exc}")

    # ---- 키보드 ----
    pressed: set[str] = set()
    kb_sub = None
    if args_cli.drive == "keyboard":
        import carb  # noqa: PLC0415
        import omni.appwindow  # noqa: PLC0415

        K = carb.input.KeyboardInput
        E = carb.input.KeyboardEventType
        keymap = {K.W: "W", K.A: "A", K.S: "S", K.D: "D"}

        def on_key(event, *_):
            if event.input in keymap:
                if event.type in (E.KEY_PRESS, E.KEY_REPEAT):
                    pressed.add(keymap[event.input])
                elif event.type == E.KEY_RELEASE:
                    pressed.discard(keymap[event.input])
            return True

        win = omni.appwindow.get_default_app_window()
        if win is None:
            raise SystemExit("창이 없다. 호스트에서 `xhost +local:root` 를 치고 다시 실행하자.")
        kb_sub = carb.input.acquire_input_interface().subscribe_to_keyboard_events(win.get_keyboard(), on_key)
        print("\n[조종] 뷰포트를 한 번 클릭하고 W/S 전진/후진, A/D 좌/우 회전. 창을 닫으면 끝.\n")

    plan = parse_plan(args_cli.plan)
    plan_edges = np.cumsum([sec for _, sec in plan])

    def scripted_cmd(t_walk: float) -> tuple[str, float, float]:
        for (key, _), edge in zip(plan, plan_edges):
            if t_walk < edge:
                return (key, *KEY_TO_CMD[key])
        return ("STAND", 0.0, 0.0)

    obstacle = scene["obstacle"]
    camera = scene["camera"]
    sim_dt = sim.get_physics_dt()
    ctrl_every = 2                      # 120 Hz 물리 / 60 Hz 제어 (rospider_wasd.py 와 같음)
    ctrl_dt = sim_dt * ctrl_every
    settle_steps = int(args_cli.settle_seconds / sim_dt)
    max_steps = settle_steps + int(args_cli.max_seconds / sim_dt)

    hold_target = robot.data.default_joint_pos.clone()
    q_leg = np.zeros(len(LEG_JOINTS), dtype=np.float32)
    phase = 0.0
    stopped_by = ""
    stop_step = None
    d_true0 = None
    root_x0 = 0.0
    rows: list[dict] = []
    result = None

    print(f"[시작] scene={args_cli.scene}, start_dist={args_cli.start_dist} m, drive={args_cli.drive}, "
          f"plan={args_cli.plan}, stop_on={args_cli.stop_on}\n")

    step = 0
    while simulation_app.is_running():
        t = step * sim_dt
        walking_phase = step >= settle_steps
        t_walk = (step - settle_steps) * sim_dt if walking_phase else 0.0

        # ---- 명령 ----
        if not walking_phase or stopped_by:
            key, vx, wz = "STAND", 0.0, 0.0
        elif args_cli.drive == "keyboard":
            vx = float("W" in pressed) - float("S" in pressed)
            wz = float("A" in pressed) - float("D" in pressed)
            key = "".join(sorted(pressed)) or "STAND"
        else:
            key, vx, wz = scripted_cmd(t_walk)

        # ---- 60 Hz 보행 제어 ----
        if step % ctrl_every == 0:
            if abs(vx) + abs(wz) > 0:
                phase = (phase + args_cli.gait_hz * ctrl_dt) % 1.0
            des = leg_targets(phase, vx, wz)
            q_leg += args_cli.smooth * (des - q_leg)
        target = hold_target.clone()
        target[:, leg_ids] = torch.as_tensor(q_leg, device=target.device, dtype=target.dtype)
        robot.set_joint_position_target(target)

        scene.write_data_to_sim()
        sim.step()
        scene.update(sim_dt)

        if args_cli.gui and args_cli.follow_cam and step % 4 == 0:
            p = (robot.data.root_pos_w[0] - scene.env_origins[0]).cpu().numpy()
            sim.set_camera_view(eye=[p[0] - 1.0, p[1] - 1.1, p[2] + 0.7], target=[p[0] + 0.2, p[1], p[2]])

        # ---- 센서 읽기 + 융합 + 기록 ----
        if walking_phase and step % args_cli.log_every == 0:
            depth = camera.data.output["distance_to_image_plane"]
            intrinsics = camera.data.intrinsic_matrices
            imu = scene["imu"].data
            q_arm = ext.arm_joint_dict(joint_names, robot.data.joint_pos[0].cpu().numpy())
            r_cam_imu = ext.r_cam_imu(q_arm)
            if params.floor_mode == "assumed_height":
                params.cam_height_m = float(robot.data.root_pos_w[0, 2].item() + ext.cam_height_in_base(q_arm))
            result = fuse(depth, intrinsics, imu.projected_gravity_b, imu.lin_acc_b, params, r_cam_imu)

            g_base = ext.r_base_imu @ imu.projected_gravity_b[0].cpu().numpy()
            pitch_deg = math.degrees(math.atan2(float(g_base[0]), -float(g_base[2])))
            roll_deg = math.degrees(math.atan2(-float(g_base[1]), -float(g_base[2])))
            root = robot.data.root_pos_w[0].cpu().numpy() - scene.env_origins[0].cpu().numpy()
            yaw = quat_to_yaw(robot.data.root_quat_w[0].cpu().numpy())
            # 정답 거리. camera.data.pos_w 는 Isaac Lab 기본 설정(update_latest_camera_pose=False)에서
            # 처음 값에 멈춰 있어서 쓰면 안 된다. 처음 한 번만 카메라 위치로 재고,
            # 그 뒤로는 몸체가 x 로 움직인 만큼 빼 준다(앞으로 곧게 걷는다고 가정).
            if d_true0 is None:
                cam_x0 = float(camera.data.pos_w[0, 0].item() - scene.env_origins[0, 0].item())
                obs_front = float(obstacle.data.root_pos_w[0, 0].item() - scene.env_origins[0, 0].item()) - 0.1
                d_true0 = obs_front - cam_x0
                root_x0 = float(root[0])
            d_true = d_true0 - (float(root[0]) - root_x0) if args_cli.scene == "box" else float("nan")

            rows.append({
                "t_s": round(t_walk, 3),
                "cmd": key,
                "base_x": round(float(root[0]), 4),
                "base_y": round(float(root[1]), 4),
                "base_z": round(float(root[2]), 4),
                "yaw_deg": round(yaw, 2),
                "pitch_deg": round(pitch_deg, 2),
                "roll_deg": round(roll_deg, 2),
                "tilt_deg": round(result.tilt_deg[0].item(), 2),
                "acc_mps2": round(result.bump_acc[0].item(), 3),
                "d_true_m": round(d_true, 4),
                "d_fused_m": round(result.d_fused[0].item(), 4),
                "d_naive_m": round(result.d_naive[0].item(), 4),
                "d_roi_m": round(result.d_roi[0].item(), 4),
                "obstacle_px": int(result.n_obstacle_px[0].item()),
                "decision_fused": DECISION_NAMES[int(result.decision[0])],
                "decision_naive": DECISION_NAMES[int(result.decision_naive[0])],
                "decision_roi": DECISION_NAMES[int(result.decision_roi[0])],
                "stopped": int(bool(stopped_by)),
            })

            if panel is not None:
                d = depth[0].squeeze(-1) if depth.dim() == 4 else depth[0]
                cam_down = math.degrees(math.asin(max(-1.0, min(1.0, -float(ext.cam_pose_in_base(q_arm)[1][2, 2])))))
                panel.update(result, d.cpu().numpy(), g_base, imu.lin_acc_b[0].cpu().numpy(), cam_down)

            # ---- 폐루프 정지 ----
            if not stopped_by and args_cli.stop_on != "none" and vx > 0:
                code = {
                    "fused": result.decision, "naive": result.decision_naive, "roi": result.decision_roi,
                }[args_cli.stop_on]
                if int(code[0]) >= DANGER:
                    stopped_by = args_cli.stop_on
                    print(f"\n[정지] t={t_walk:.2f}s, {args_cli.stop_on} 판정 "
                          f"{DECISION_NAMES[int(code[0])]} → 멈춤. d_true={d_true:.3f} m, "
                          f"d_fused={result.d_fused[0].item():.3f} m")

            if step % 60 == 0:
                sys.stdout.write(
                    f"\rt{t_walk:5.1f}s {key:<5s} x{root[0]:+.3f} pitch{pitch_deg:+5.1f} roll{roll_deg:+5.1f} "
                    f"d_true{d_true:6.3f} d_f{result.d_fused[0].item():6.3f} "
                    f"{DECISION_NAMES[int(result.decision[0])]:<11s}"
                )
                sys.stdout.flush()

        if stopped_by and stop_step is None:
            stop_step = step
        step += 1
        if args_cli.drive == "script":
            if step >= max_steps:
                break
            # 계획이 끝났거나 멈춘 뒤 1초 더 기록하고 끝낸다
            if walking_phase and t_walk > plan_edges[-1] + 1.0:
                break
            if stop_step is not None and (step - stop_step) * sim_dt > 1.0:
                break

    kb_sub = None  # noqa: F841

    if rows:
        csv_path = out_dir / f"{args_cli.tag}_log.csv"
        with csv_path.open("w", newline="", encoding="utf-8") as fh:
            writer = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)
        print(f"\n\n[완료] 로그 {csv_path} ({len(rows)} 행)")
        save_summary_plot(rows, out_dir / f"{args_cli.tag}_plot.png")
        moved = rows[-1]["base_x"] - rows[0]["base_x"]
        print(f"[요약] 전진 거리 {moved:+.3f} m, 최대 기울기 {max(r['tilt_deg'] for r in rows):.1f} deg"
              + (f", {stopped_by} 판정으로 정지 (d_true={rows[-1]['d_true_m']:.3f} m)" if stopped_by else ""))
        if abs(moved) < 0.05 and any(r["cmd"] == "W" for r in rows):
            print("[주의] W 를 줬는데 거의 안 움직였다. 몸이 바닥에 끌리거나 미끄러지는지 --gui 로 보자"
                  " (--spawn_z, --gains, 다리 부호를 확인).")


def save_summary_plot(rows: list[dict], path: Path) -> None:
    """시간축 그래프 3개: 거리(정답 vs 추정), 몸체 자세, 판정. 그림 글자는 영문(컨테이너에 한글 폰트 없음)."""
    try:
        import matplotlib  # noqa: PLC0415

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt  # noqa: PLC0415
    except ImportError:
        print("[건너뜀] matplotlib 이 없어 그래프를 못 그린다. `pip install matplotlib`")
        return
    t = [r["t_s"] for r in rows]
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    ax[0].plot(t, [r["d_true_m"] for r in rows], "k-", lw=2, label="true distance")
    ax[0].plot(t, [r["d_fused_m"] for r in rows], label="d_fused (depth+IMU)")
    ax[0].plot(t, [r["d_naive_m"] for r in rows], label="d_naive (depth only)")
    ax[0].plot(t, [r["d_roi_m"] for r in rows], label="d_roi (fixed ROI)")
    ax[0].set_ylabel("distance [m]")
    ax[0].set_ylim(0, 2.0)
    ax[0].legend(loc="upper right", fontsize=8)
    ax[0].grid(alpha=0.3)
    ax[1].plot(t, [r["pitch_deg"] for r in rows], label="pitch")
    ax[1].plot(t, [r["roll_deg"] for r in rows], label="roll")
    ax[1].set_ylabel("body angle [deg]")
    ax[1].legend(loc="upper right", fontsize=8)
    ax[1].grid(alpha=0.3)
    levels = {"CLEAR": 0, "WARN": 1, "DANGER": 2, "STOP_TILT": 3, "STOP_IMPACT": 4}
    for key, lab in (("decision_fused", "fused"), ("decision_naive", "depth only"), ("decision_roi", "fixed ROI")):
        ax[2].step(t, [levels[r[key]] for r in rows], where="post", label=lab)
    ax[2].set_yticks(list(levels.values()), list(levels.keys()), fontsize=8)
    ax[2].set_xlabel("time since walking started [s]")
    ax[2].legend(loc="upper left", fontsize=8)
    ax[2].grid(alpha=0.3)
    fig.suptitle("RosPider walking: depth + IMU fusion")
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    print(f"[완료] 그래프 {path}")


if __name__ == "__main__":
    import traceback

    _code = 0
    try:
        main()
    except Exception:
        traceback.print_exc()
        _code = 1
    shutdown(simulation_app, _code)
