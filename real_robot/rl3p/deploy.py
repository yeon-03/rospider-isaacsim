#!/usr/bin/env python3
"""실물 ROSpider 에서 3-p 정책(18 Hz, 땅 못 봄, CPG + RL)을 돌린다. 로봇 Jetson 에서 실행.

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
import argparse, math, os, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu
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
        self.skip = set()
        self.fill = rc.DEFAULT_JPOS.copy()     # main 에서 정책 기본자세로 바꿈
        for rel in (ReliabilityPolicy.BEST_EFFORT, ReliabilityPolicy.RELIABLE):
            q = QoSProfile(reliability=rel, history=HistoryPolicy.KEEP_LAST, depth=1)
            self.create_subscription(Imu, "/ros_robot_controller/imu_raw", self.cb_imu, q)
        if not self.cli.wait_for_service(timeout_sec=5.0):
            sys.exit("get_state 서비스 없음 (ros_robot_controller 노드를 켤 것)")

    def cb_imu(self, m):
        a, w = m.linear_acceleration, m.angular_velocity
        self.acc = np.array([a.y, -a.x, a.z])          # 몸 기준 (앞, 왼쪽, 위)
        self.gyr = np.array([w.y, -w.x, w.z])
        self.imu_t = time.monotonic()

    def read_joints(self, prev=None, tries=3):
        """관측 순서 18 관절 rad. skip 에 든 서보(고장)는 읽지 않고 self.fill 값(마지막 명령)을 쓴다.
        서보 하나가 빈 값을 주면 다시 읽고, 그래도 비면 prev 값을 쓴다. 실패하면 None."""
        use = [k for k in range(18) if IDS[k] not in self.skip]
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
    a = ap.parse_args()

    rclpy.init()
    n = Robot()
    n.skip = set(a.skip)
    n.fill = rc.CFGS[a.exp]["default"].copy()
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

    # IMU 2초: 자이로 치우침, 처음 기울기
    print("IMU 2초 측정 (움직이지 말 것)", flush=True)
    gs, acs = [], []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 2.0:
        rclpy.spin_once(n, timeout_sec=0.02)
        if n.gyr is not None:
            gs.append(n.gyr.copy()); acs.append(n.acc.copy())
    if len(gs) < 20:
        sys.exit("IMU 값이 안 들어온다")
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
    q_prev = n.read_joints()
    t_prev = time.monotonic()
    log = {k: [] for k in ("t", "loop_dt", "obs", "act", "target", "jpos", "jvel", "angv", "grav", "cmd", "phase")}
    steps = int(a.secs / dt)
    why = "시간 끝"
    print(f"정책 시작: {steps} 스텝, vx {a.vx}, vy {a.vy}, 서보 {'보냄' if send else '안 보냄(dry)'}", flush=True)
    try:
        for k in range(steps):
            t_loop = time.monotonic()
            rclpy.spin_once(n, timeout_sec=0.0)
            q = n.read_joints(prev=q_prev)
            if q is None:
                why = "관절 읽기 실패"; break
            now = time.monotonic()
            ldt = max(now - t_prev, 1e-3)
            jvel = (q - q_prev) / ldt
            q_prev, t_prev = q, now
            angv = n.gyr - bias
            g_new = -n.acc / np.linalg.norm(n.acc)
            grav = (1 - a.grav_lpf) * grav + a.grav_lpf * g_new
            grav /= np.linalg.norm(grav)
            yaw += angv[2] * ldt
            herr = (0.0 - yaw + math.pi) % (2 * math.pi) - math.pi
            moving = a.vx > 0 or a.vy != 0
            cmd = np.array([a.vx, a.vy, rc.heading_wz(herr) if moving else 0.0])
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
                print(f"t {k * dt:4.1f}s 루프 {ldt * 1000:3.0f}ms |a|max {np.abs(act).max():.2f} 기울기 {tilt:4.1f}도 "
                      f"방향 {math.degrees(yaw):+5.1f}도 박자 {phase_now:.2f}", flush=True)
            left = dt - (time.monotonic() - t_loop)
            if left > 0:
                spin_for(n, left)
    except KeyboardInterrupt:
        why = "Ctrl+C"
    print("멈춤:", why, flush=True)
    if send:
        print("시작 자세로 2초에 걸쳐 돌아감", flush=True)
        n.send(cfg["default"], 1.0); spin_for(n, 1.2)
        n.send(q_start, 2.0); spin_for(n, 2.3)
    os.makedirs(os.path.expanduser("~/rl3p/logs"), exist_ok=True)
    out = os.path.expanduser(time.strftime(f"~/rl3p/logs/deploy_{a.exp}_{a.mode}_%H%M%S.npz"))
    np.savez(out, why=why, vx=a.vx, vy=a.vy, **{k: np.array(v) for k, v in log.items()})
    ld = np.array(log["loop_dt"])
    if len(ld):
        print(f"루프 평균 {ld.mean() * 1000:.0f} ms (목표 {dt * 1000:.0f}), 최대 {ld.max() * 1000:.0f} ms · 서보 빈 값 {n.read_miss}번 · 저장 {out}", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
