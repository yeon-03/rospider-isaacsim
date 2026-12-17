#!/usr/bin/env python3
"""deploy_safe.py (12/7, 새 deploy.py 기반) = 원본 deploy.py + 외부 속도 명령 + 모터 보호용 정지.
원본 deploy.py 는 그대로 두고 이 파일만 쓴다. 3q · 3r · 3s 정책 (EXP) 그대로 지원.

바뀐 점
  * --cmd_topic (기본 /aruco_stop/cmd, Twist) 로 앞(linear.x) · 옆(linear.y, + 왼쪽) · 회전(angular.z, + 왼쪽) 을 받는다.
    앞 = 0 ~ --vx, 옆 = ±--vy_max, 회전 = ±--wz_max 로 자른다. 회전 명령이 없으면 원본처럼 방향을 유지하고,
    회전 명령을 받은 뒤에는 '그때 방향' 을 새로 유지한다.
  * 신호가 --cmd_timeout(0.5 s) 넘게 없으면 0 (제자리 서기). 일반 모드에서는 --cmd_lost_end 넘게 없으면 끝냄
    (hold 모드는 안 끝내고 서서 기다림 -> 서 있기 상한 --max_idle_s 에서 앉음).
  * 끝내는 조건 (모두 같은 순서로 천천히 앉음: 기본자세 --end_settle_s -> 시작 자세 --sit_s)
      - 일반 모드: 움직이다 0 이 --stop_hold(1.5 s) 이어지면 끝 (예: 용접판 앞 정지)
      - --hold 모드: 0 이어도 안 끝남 (정렬 중 측정용). /aruco_stop/finish (std_msgs/Bool true) 를 받으면 끝
      - 서 있기만 하는 시간이 --max_idle_s 를 넘으면 끝 (토크 건 채 오래 서 있지 않게)
      - Ctrl+C / SIGINT, 시간 끝, 기울기 · 정책 출력 이상
  * --no_cmd 면 원본처럼 --vx --vy 로만 걷는다.
  * 모터 보호 (12/7)
      - 배터리: 시작 때 --bat_start(10.8 V) 미만이면 안 일어섬. 걷다가 --bat_run(10.3 V) 아래가 1초 이어지면 천천히 앉음
      - 서보 응답: 한 서보가 최근 --miss_win_s(2 s) 동안 --miss_frac(20 %) 넘게 빈 값이면 천천히 앉음
      - 온도: 시작 전 · 끝난 뒤 다리 서보 온도를 읽어 출력. --temp_max(60 °C) 넘는 게 있으면 안 일어섬
        (서보 드라이버가 온도를 안 주면 '온도 읽기 안 됨' 만 출력하고 계속)

--- 아래는 원본 deploy.py 설명 ---
실물 ROSpider 에서 3-p 정책(18 Hz, 땅 못 봄, CPG + RL)을 돌린다. 로봇 Jetson 에서 실행.

  python3 deploy.py --mode dry  --secs 5          서보에 안 보냄. 센서 읽고 정책만 계산해서 출력 (안전)
  python3 deploy.py --mode stand                  ⚠️ 시뮬 기본자세로 3초에 걸쳐 일어서고 끝 (정책 안 돌림)
  python3 deploy.py --mode run  --secs 5 --vx 0.15   ⚠️ 시뮬 기본자세로 일어선 뒤 정책으로 걷기. 끝나면 시작 자세로 돌아감
  --vx 0 이면 제자리에 서 있기 (정지 명령)

준비: 로봇에서 ~/.stop_ros.sh 후 ros2 launch ros_robot_controller ros_robot_controller.launch.py
기록: ~/rl3p/logs/deploy_<시각>.npz (스텝마다 관측, 행동, 목표, 관절, IMU, 루프 시간)

시뮬과 맞춘 것 (real/MEASURE.md):
  * 드라이버 각도(펄스 -> rad) = URDF 각도. coxa_RM 만 부호 반대
  * IMU 몸 기준 = (imu_y, -imu_x, imu_z). 자이로도 같음. 시작 때 2초 정지해서 자이로 치우침을 뺌
  * 관절 속도는 서보가 안 주므로 위치 차이 / 실제 루프 시간
  * 방향 오차는 자이로 z 를 쌓아서 계산, 직진 명령의 회전 속도는 0.5 x 방향 오차 (시뮬 명령과 같음)
알려진 차이: 실물 시작 자세(몸 6 cm)는 시뮬 기본자세(몸 12 cm)와 다르다 → 먼저 시뮬 기본자세로 일어선다.
"""
import argparse, math, os, signal, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from ros_robot_controller_msgs.srv import GetBusServoState
from ros_robot_controller_msgs.msg import GetBusServoCmd, ServosPosition, ServoPosition

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rl_core as rc  # noqa: E402

# (서보 ID, 뒤집힘) servo_controller.yaml. coxa_RM 은 URDF 와 반대라 뒤집힘을 바꿔 쓴다 (MEASURE.md 2절)
SERVO = {"coxa_LF": (5, True), "femur_LF": (3, True), "tibla_LF": (1, True),
         "coxa_LM": (11, True), "femur_LM": (9, True), "tibla_LM": (7, True),
         "coxa_LR": (17, True), "femur_LR": (15, True), "tibla_LR": (13, True),
         "coxa_RF": (6, True), "femur_RF": (4, False), "tibla_RF": (2, False),
         "coxa_RM": (12, True), "femur_RM": (10, False), "tibla_RM": (8, False),
         "coxa_RR": (18, True), "femur_RR": (16, False), "tibla_RR": (14, False)}
TICK = 240.0 / 1000.0 * math.pi / 180.0
IDS = [SERVO[j][0] for j in rc.OBS_JOINTS]          # 관측 순서
FLIP = [SERVO[j][1] for j in rc.OBS_JOINTS]
LIMIT = 2.0                                          # rad, 목표 자르기


def to_rad(p, f):
    return ((500 - p) if f else (p - 500)) * TICK


def to_pulse(r, f):
    r = max(-LIMIT, min(LIMIT, r))
    return int(round(min(1000, max(0, 500 - r / TICK if f else 500 + r / TICK))))


class Robot(Node):
    def __init__(self):
        super().__init__("rl3p")
        self.cli = self.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
        self.pub = self.create_publisher(ServosPosition, "/ros_robot_controller/bus_servo/set_position", 1)
        self.acc = None; self.gyr = None; self.imu_t = None
        self.read_miss = 0
        self.ext = None; self.ext_t = None; self.finish = False
        self.last_miss = []          # 이번 읽기에서 빈 값이었던 서보 ID
        self.bat_v = None; self.bat_t = None
        self.skip = set()
        self.fill = rc.DEFAULT_JPOS.copy()     # main 에서 정책 기본자세로 바꿈
        for rel in (ReliabilityPolicy.BEST_EFFORT, ReliabilityPolicy.RELIABLE):
            q = QoSProfile(reliability=rel, history=HistoryPolicy.KEEP_LAST, depth=1)
            self.create_subscription(Imu, "/ros_robot_controller/imu_raw", self.cb_imu, q)
        if not self.cli.wait_for_service(timeout_sec=5.0):
            sys.exit("get_state 서비스 없음 (ros_robot_controller 노드를 켤 것)")

    def listen_cmd(self, topic, finish_topic):
        self.create_subscription(Twist, topic, self.cb_cmd, 10)
        self.create_subscription(Bool, finish_topic, self.cb_finish, 10)

    def cb_cmd(self, m):
        self.ext = (float(m.linear.x), float(m.linear.y), float(m.angular.z))
        self.ext_t = time.monotonic()

    def listen_battery(self, topic):
        """배터리 토픽 형식을 보고 구독 (std_msgs UInt16 등, 값이 mV 면 V 로)."""
        import importlib
        for _ in range(20):
            types = dict(self.get_topic_names_and_types())
            if topic in types:
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        tl = dict(self.get_topic_names_and_types()).get(topic, [])
        if not tl:
            print(f"[배터리] {topic} 토픽 없음 -> 배터리 감시 안 함", flush=True)
            return False
        pkg, _, name = tl[0].split("/")
        cls = getattr(importlib.import_module(f"{pkg}.msg"), name)

        def cb(m):
            v = float(getattr(m, "data", 0.0))
            v = v / 1000.0 if v > 100 else v
            self.bat_v = v if self.bat_v is None else 0.8 * self.bat_v + 0.2 * v
            self.bat_t = time.monotonic()
        self.create_subscription(cls, topic, cb, 10)
        return True

    def read_temps(self):
        """다리 서보 온도 {ID: °C}. 드라이버가 안 주면 None."""
        try:
            req = GetBusServoState.Request()
            for i in IDS:
                c = GetBusServoCmd(); c.id = i
                if not hasattr(c, "get_temperature"):
                    return None
                c.get_temperature = 1
                req.cmd.append(c)
            f = self.cli.call_async(req)
            rclpy.spin_until_future_complete(self, f, timeout_sec=1.0)
            r = f.result()
            if r is None or not r.success:
                return None
            out = {}
            for i, st in zip(IDS, r.state):
                t = getattr(st, "temperature", None)
                if t is not None and len(t):
                    out[i] = int(t[-1])
            return out or None
        except Exception as e:      # 형식이 달라도 걷기는 막지 않음
            print(f"[온도] 읽기 실패: {e}", flush=True)
            return None

    def cb_finish(self, m):
        if m.data:
            self.finish = True

    def cb_imu(self, m):
        a, w = m.linear_acceleration, m.angular_velocity
        self.acc = np.array([a.y, -a.x, a.z])          # 몸 기준 (앞, 왼쪽, 위)
        self.gyr = np.array([w.y, -w.x, w.z])
        self.imu_t = time.monotonic()

    def read_joints(self, prev=None, tries=3):
        """관측 순서 18 관절 rad. skip 에 든 서보(고장)는 읽지 않고 self.fill 값(마지막 명령)을 쓴다.
        서보 하나가 빈 값을 주면 다시 읽고, 그래도 비면 prev 값을 쓴다. 실패하면 None."""
        use = [k for k in range(18) if IDS[k] not in self.skip]
        self.last_miss = []
        for _ in range(tries):
            req = GetBusServoState.Request()
            for k in use:
                c = GetBusServoCmd(); c.id = IDS[k]; c.get_position = 1
                req.cmd.append(c)
            f = self.cli.call_async(req)
            rclpy.spin_until_future_complete(self, f, timeout_sec=0.5)
            r = f.result()
            if r is None or not r.success or len(r.state) < len(use):
                continue
            q = self.fill.copy()
            got = np.zeros(18, dtype=bool)
            for k, s in zip(use, r.state):
                if len(s.position):
                    q[k] = to_rad(int(s.position[-1]), FLIP[k]); got[k] = True
            miss = [k for k in use if not got[k]]
            if not miss:
                return q
            self.read_miss += len(miss)
            self.last_miss = [IDS[k] for k in miss]
            if prev is not None:
                q[miss] = prev[miss]
                return q
            print("  빈 값 서보:", [IDS[k] for k in miss], flush=True)
        return None

    def wait_pub(self):
        t = time.time()
        while self.pub.get_subscription_count() == 0 and time.time() - t < 5.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.pub.get_subscription_count() > 0

    def send(self, q_obs, duration):
        m = ServosPosition(); m.duration = float(duration)
        for i, f, r in zip(IDS, FLIP, q_obs):
            s = ServoPosition(); s.id = i; s.position = to_pulse(float(r), f)
            m.position.append(s)
        self.pub.publish(m)


def spin_for(node, secs):
    t = time.monotonic()
    while time.monotonic() - t < secs:
        rclpy.spin_once(node, timeout_sec=0.01)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["dry", "stand", "run"], default="dry")
    ap.add_argument("--secs", type=float, default=5.0)
    ap.add_argument("--vx", type=float, default=0.15)
    ap.add_argument("--vy", type=float, default=0.0, help="옆 속도 m/s (+ 왼쪽). 옆걸음 정책(--exp 3r)에서만 씀")
    ap.add_argument("--exp", choices=sorted(rc.CFGS), default="3p", help="정책 종류 (CPG 설정이 다름)")
    ap.add_argument("--policy", default=None, help="기본: policy_<exp>.npz")
    ap.add_argument("--duration", type=float, default=0.0, help="서보 명령 이동 시간 [s] (0 = 최대 속도)")
    ap.add_argument("--act_kill", type=float, default=3.0, help="정책 출력 |a| 가 이보다 크면 멈춤 (시뮬 최대 약 1.3)")
    ap.add_argument("--tilt_kill", type=float, default=35.0, help="기울기 [도] 넘으면 멈춤")
    ap.add_argument("--skip", type=int, nargs="*", default=[1], help="읽지 않을 고장 서보 ID (기본: 1 = LF 무릎). 마지막 명령값으로 채움")
    ap.add_argument("--grav_lpf", type=float, default=0.3, help="중력 방향 저역통과 (새 값 비율)")
    ap.add_argument("--cmd_topic", default="/aruco_stop/cmd", help="외부 속도 명령 (Twist)")
    ap.add_argument("--finish_topic", default="/aruco_stop/finish", help="끝내기 신호 (Bool)")
    ap.add_argument("--no_cmd", action="store_true", help="외부 명령 안 씀 (원본 deploy.py 와 같음)")
    ap.add_argument("--vy_max", type=float, default=0.10, help="옆 속도 상한 [m/s]")
    ap.add_argument("--wz_max", type=float, default=0.30, help="회전 속도 상한 [rad/s]")
    ap.add_argument("--cmd_timeout", type=float, default=0.5, help="신호가 이보다 오래 없으면 0")
    ap.add_argument("--cmd_lost_end", type=float, default=2.0, help="신호가 이보다 오래 없으면 끝냄")
    ap.add_argument("--stop_hold", type=float, default=1.5, help="(일반 모드) 움직이다 0 이 이만큼 이어지면 끝냄")
    ap.add_argument("--hold", action="store_true", help="0 이어도 안 끝남. finish 신호로 끝냄 (정렬용)")
    ap.add_argument("--max_idle_s", type=float, default=10.0, help="서 있기만 하는 최대 시간 [s] (모터 보호)")
    ap.add_argument("--end_settle_s", type=float, default=2.0, help="끝나면 기본자세로 돌아가는 시간 [s]")
    ap.add_argument("--sit_s", type=float, default=3.0, help="시작 자세로 앉는 시간 [s]")
    ap.add_argument("--battery_topic", default="/ros_robot_controller/battery")
    ap.add_argument("--bat_start", type=float, default=10.8, help="이 전압 미만이면 시작 안 함 [V]")
    ap.add_argument("--bat_run", type=float, default=10.3, help="걷다가 이 아래가 1초 이어지면 앉음 [V]")
    ap.add_argument("--miss_win_s", type=float, default=2.0, help="서보 빈 값 감시 창 [s]")
    ap.add_argument("--miss_frac", type=float, default=0.2, help="한 서보가 창 안에서 이 비율 넘게 빈 값이면 앉음")
    ap.add_argument("--temp_max", type=float, default=60.0, help="시작 전 다리 서보 온도가 이 값 넘으면 시작 안 함 [°C]")
    a = ap.parse_args()

    # Ctrl+C · pkill -INT · pkill(-TERM) 모두 '천천히 앉기' 로 끝나게: 예외 대신 표시만 하고 루프에서 확인한다.
    # (백그라운드로 띄우면 SIGINT 가 무시된 채 시작될 수 있어서 직접 다시 건다)
    stop_req = {"why": None}
    def on_stop(signum, frame):
        stop_req["why"] = {signal.SIGINT: "Ctrl+C", signal.SIGTERM: "종료 신호"}.get(signum, f"신호 {signum}")
    signal.signal(signal.SIGINT, on_stop)
    signal.signal(signal.SIGTERM, on_stop)

    rclpy.init()
    n = Robot()
    n.skip = set(a.skip)
    n.fill = rc.CFGS[a.exp]["default"].copy()
    use_cmd = not a.no_cmd
    if use_cmd:
        n.listen_cmd(a.cmd_topic, a.finish_topic)
        print(f"외부 명령 받음: {a.cmd_topic} (앞 0~{a.vx}, 옆 ±{a.vy_max}, 회전 ±{a.wz_max}), "
              f"{'hold 모드 (finish 로 끝)' if a.hold else f'0 이 {a.stop_hold}s 이어지면 끝'}, 서 있기 최대 {a.max_idle_s}s", flush=True)
    if n.skip:
        print("읽지 않는 서보 (명령값으로 대신함):", sorted(n.skip), flush=True)
    here = os.path.dirname(os.path.abspath(__file__))
    pol = rc.Policy(a.policy or os.path.join(here, f"policy_{a.exp}.npz"))
    cfg = rc.CFGS[a.exp]
    print(f"정책 {a.exp}, 걸음 빠르기 범위 {cfg['freq_scale']}", flush=True)
    dt = cfg["step_dt"]
    send = a.mode != "dry"
    if send and not n.wait_pub():
        sys.exit("서보 명령을 받는 노드가 없다")

    has_bat = n.listen_battery(a.battery_topic)
    # 시작 전 점검 (모터 보호): 온도 · 배터리
    temps0 = n.read_temps() if send else None
    if temps0:
        hot = {i: t for i, t in temps0.items() if t > a.temp_max}
        print(f"[온도] 시작 전 최고 {max(temps0.values())}°C (ID {max(temps0, key=temps0.get)})", flush=True)
        if hot:
            sys.exit(f"[온도] {a.temp_max:.0f}°C 넘는 서보 {hot} -> 식힌 뒤 다시 (안 일어섬)")
    elif send:
        print("[온도] 읽기 안 됨 (드라이버가 온도를 안 줌) -> 사람이 확인", flush=True)

    # IMU 2초: 자이로 치우침, 처음 기울기
    print("IMU 2초 측정 (움직이지 말 것)", flush=True)
    gs, acs = [], []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 2.0:
        if stop_req["why"]:
            sys.exit(f"시작 전에 멈춤 ({stop_req['why']}) - 서보에 아무것도 안 보냄")
        rclpy.spin_once(n, timeout_sec=0.02)
        if n.gyr is not None:
            gs.append(n.gyr.copy()); acs.append(n.acc.copy())
    if len(gs) < 20:
        sys.exit("IMU 값이 안 들어온다")
    if has_bat:
        if n.bat_v is None:
            print("[배터리] 값이 안 들어옴 -> 감시 안 함", flush=True)
        else:
            print(f"[배터리] {n.bat_v:.2f} V", flush=True)
            if send and n.bat_v < a.bat_start:
                sys.exit(f"[배터리] {n.bat_v:.2f} V < {a.bat_start} V -> 충전 후 다시 (안 일어섬)")
    bias = np.mean(gs, axis=0)
    grav = -np.mean(acs, axis=0); grav /= np.linalg.norm(grav)
    print(f"자이로 치우침 {np.round(bias, 4)}, 중력 방향 {np.round(grav, 3)}", flush=True)

    q_start = n.read_joints()
    if q_start is None:
        sys.exit("관절 읽기 실패")
    print("시작 자세 (rad, coxa / femur / tibla):", np.round(q_start, 2), flush=True)

    if send:
        print("시뮬 기본자세로 3초에 걸쳐 일어섬", flush=True)
        n.send(cfg["default"], 3.0)
        spin_for(n, 3.5)
        q = n.read_joints()
        err = np.abs(q - cfg["default"])
        print(f"기본자세 오차 최대 {err.max():.2f} rad ({rc.OBS_JOINTS[int(err.argmax())]})", flush=True)
        if a.mode == "stand":
            rclpy.shutdown(); return

    ob = rc.ObsBuilder(cfg["default"])
    cpg = rc.CPG(cfg=cfg, start_phase=0.0)
    last = np.zeros(22)
    yaw = 0.0
    yaw_ref = 0.0           # 유지할 방향. 회전 명령을 받는 동안은 지금 방향을 따라간다
    walked = False
    idle_since = None
    from collections import deque
    miss_hist = deque(maxlen=max(1, int(a.miss_win_s / dt)))
    low_bat_since = None
    q_prev = n.read_joints()
    t_prev = time.monotonic()
    log = {k: [] for k in ("t", "loop_dt", "obs", "act", "target", "jpos", "jvel", "angv", "grav", "cmd", "phase")}
    steps = int(a.secs / dt)
    why = "시간 끝"
    print(f"정책 시작: {steps} 스텝, vx {a.vx}, vy {a.vy}, 서보 {'보냄' if send else '안 보냄(dry)'}", flush=True)
    if stop_req["why"]:             # 일어서는 중에 멈추라고 했으면 걷지 않고 바로 앉기
        steps, why = 0, stop_req["why"]
    try:
        for k in range(steps):
            if stop_req["why"]:
                why = stop_req["why"]; break
            t_loop = time.monotonic()
            rclpy.spin_once(n, timeout_sec=0.0)
            q = n.read_joints(prev=q_prev)
            if q is None:
                why = "관절 읽기 실패"; break
            # 서보 응답 감시
            miss_hist.append(set(n.last_miss))
            if len(miss_hist) == miss_hist.maxlen:
                cnt = {}
                for sset in miss_hist:
                    for i in sset:
                        cnt[i] = cnt.get(i, 0) + 1
                bad = {i: c / len(miss_hist) for i, c in cnt.items() if c / len(miss_hist) > a.miss_frac}
                if bad:
                    why = "서보 응답 불량 " + ", ".join(f"ID {i} {f * 100:.0f}%" for i, f in bad.items()); break
            # 배터리 감시
            if n.bat_v is not None and send:
                if n.bat_v < a.bat_run:
                    low_bat_since = low_bat_since or time.monotonic()
                    if time.monotonic() - low_bat_since > 1.0:
                        why = f"배터리 {n.bat_v:.2f} V < {a.bat_run} V"; break
                else:
                    low_bat_since = None
            now = time.monotonic()
            ldt = max(now - t_prev, 1e-3)
            jvel = (q - q_prev) / ldt
            q_prev, t_prev = q, now
            angv = n.gyr - bias
            g_new = -n.acc / np.linalg.norm(n.acc)
            grav = (1 - a.grav_lpf) * grav + a.grav_lpf * g_new
            grav /= np.linalg.norm(grav)
            yaw += angv[2] * ldt
            if use_cmd:
                age = None if n.ext_t is None else now - n.ext_t
                if n.finish:
                    why = "끝내기 신호 (finish)"; break
                if age is None or age > a.cmd_timeout:
                    vx = vy = wz = 0.0
                    # hold 모드에서는 명령 보내던 프로그램이 끝나도 서서 기다림 (끝내는 건 finish / 서 있기 상한)
                    if not a.hold and age is not None and age > a.cmd_lost_end:
                        why = f"외부 명령 끊김 {age:.1f}s"; break
                else:
                    vx = max(0.0, min(a.vx, n.ext[0]))
                    vy = max(-a.vy_max, min(a.vy_max, n.ext[1]))
                    wz = max(-a.wz_max, min(a.wz_max, n.ext[2]))
            else:
                vx, vy, wz = a.vx, a.vy, 0.0
            turning = abs(wz) > 1e-3
            if turning:
                yaw_ref = yaw          # 회전 중에는 지금 방향을 새 기준으로
            herr = (yaw_ref - yaw + math.pi) % (2 * math.pi) - math.pi
            moving = vx > 1e-6 or abs(vy) > 1e-6 or turning
            if moving:
                walked, idle_since = True, None
            else:
                idle_since = now if idle_since is None else idle_since
                if now - idle_since > a.max_idle_s:
                    why = f"서 있기 {a.max_idle_s:.0f}s 넘음 (모터 보호)"; break
                if use_cmd and walked and not a.hold and now - idle_since > a.stop_hold:
                    why = "정지 신호"; break
            cmd = np.array([vx, vy, wz if turning else (rc.heading_wz(herr) if moving else 0.0)])
            obs = ob.build(angv, grav, cmd, q, jvel, last, cpg.phase, herr)
            act = pol(obs)
            phase_now = cpg.phase
            tgt_leg = cpg.step(act, cmd)
            tgt = tgt_leg[rc.CPG_TO_OBS]
            last = np.clip(act, -1.0, 1.0)
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, -grav[2]))))
            for key, v in (("t", now), ("loop_dt", ldt), ("obs", obs), ("act", act), ("target", tgt), ("jpos", q),
                           ("jvel", jvel), ("angv", angv), ("grav", grav), ("cmd", cmd), ("phase", phase_now)):
                log[key].append(v)
            if np.abs(act).max() > a.act_kill:
                why = f"정책 출력 {np.abs(act).max():.2f} > {a.act_kill}"; break
            if tilt > a.tilt_kill:
                why = f"기울기 {tilt:.0f}도 > {a.tilt_kill}"; break
            n.fill = tgt.copy()          # 고장 서보는 명령한 대로 움직였다고 본다
            if send:
                n.send(tgt, a.duration)
            if k % 9 == 0:
                print(f"t {k * dt:4.1f}s 루프 {ldt * 1000:3.0f}ms 명령 {cmd[0]:+.2f} {cmd[1]:+.2f} {cmd[2]:+.2f} |a|max {np.abs(act).max():.2f} 기울기 {tilt:4.1f}도 "
                      f"방향 {math.degrees(yaw):+5.1f}도 박자 {phase_now:.2f}", flush=True)
            left = dt - (time.monotonic() - t_loop)
            if left > 0:
                spin_for(n, left)
    except KeyboardInterrupt:
        why = "Ctrl+C"
    print("멈춤:", why, flush=True)
    if send:
        print(f"기본자세 {a.end_settle_s:.0f}초 -> 시작 자세로 {a.sit_s:.0f}초에 걸쳐 돌아감", flush=True)
        n.send(cfg["default"], a.end_settle_s); spin_for(n, a.end_settle_s + 0.2)
        n.send(q_start, a.sit_s); spin_for(n, a.sit_s + 0.3)
    if send:
        temps1 = n.read_temps()
        if temps1:
            top = sorted(temps1.items(), key=lambda kv: -kv[1])[:3]
            print("[온도] 끝난 뒤 높은 순: " + ", ".join(f"ID {i} {t}°C" for i, t in top), flush=True)
    if n.bat_v is not None:
        print(f"[배터리] 끝난 뒤 {n.bat_v:.2f} V", flush=True)
    os.makedirs(os.path.expanduser("~/rl3p/logs"), exist_ok=True)
    out = os.path.expanduser(time.strftime(f"~/rl3p/logs/deploy_safe_{a.exp}_{a.mode}_%H%M%S.npz"))
    np.savez(out, why=why, vx=a.vx, vy=a.vy, **{k: np.array(v) for k, v in log.items()})
    ld = np.array(log["loop_dt"])
    if len(ld):
        print(f"루프 평균 {ld.mean() * 1000:.0f} ms (목표 {dt * 1000:.0f}), 최대 {ld.max() * 1000:.0f} ms · 서보 빈 값 {n.read_miss}번 · 저장 {out}", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
