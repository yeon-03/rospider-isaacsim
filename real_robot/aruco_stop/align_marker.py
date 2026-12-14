#!/usr/bin/env python3
"""align_marker.py - 용접판 작은 태그(ID 1)를 보고 '정해 둔 자리' 에 몸을 맞춘다 (각도 -> 좌우 -> 거리).

~/aruco_stop 에 big_marker_lead.py 와 같이 둔다 (태그 찾기 · 영상 변환 · 화면을 거기서 가져다 씀).
걷기는 deploy_safe.py --hold 가 하고, 이 파일은 /aruco_stop/cmd 로 짧은 명령만 보낸다.

모드
  watch : 안 움직임. 태그 좌우 x · 거리 z · 판 각도 yaw 와 '필요한 동작' 을 계속 출력. 부호 확인용
  noise : 안 움직임. --secs 동안 재서 x z yaw 의 흔들림(표준편차)을 출력 -> 허용 오차를 정하는 근거
  teach : 안 움직임. 로봇을 손으로 '용접하기 좋은 자리' 에 두고 실행 -> 그때 x z yaw 를 목표로 저장 (align_target.json)
  calib : ⚠️ 움직임. 명령 하나(--axis vy|wz|vx, --cmd, --dur)를 보내고 전후를 재서 '명령 대비 실제' 비율(gain)을 계산
          (deploy_safe --hold 가 켜져 있어야 함). logs/calib.csv 에 쌓임
  align : 서서 재기 -> 가장 먼저 고칠 것 하나만 짧게 움직이기 -> 다시 재기 ... (각도 -> 좌우 -> 거리)

각도(yaw)는 큰 태그(ID 2, 15 cm, 판 뒤 가벽)가 보이면 그걸로 잰다 (작은 태그 3.5 cm 는 각도가 몇 도씩 흔들림).
안 보이면 작은 태그로. teach 때 쓴 쪽과 같은 쪽으로만 비교한다.

align 규칙 (모터 보호)
  * 한 번에 한 가지만, 짧게 (--min_pulse ~ --max_pulse 초). 움직인 뒤 --settle_s 기다렸다가 --measure_s 동안 중앙값으로 잰다
  * 최대 --max_iter 번, 전체 --max_time 초. 넘으면 그 자리에서 멈춤
  * 뒤로는 안 간다 (정책이 후진을 안 배움). 목표보다 가까우면 거리 보정은 건너뛴다
  * 끝나면 --finish 일 때 /aruco_stop/finish 를 보내 deploy_safe 가 천천히 앉게 한다
  * --pan19 : 몸 보정이 끝난 뒤 팔 19번(몸통 위 좌우 회전)을 돌려 태그를 화면 가운데(x 0)에 맞춘다
              (카메라가 팔에 달려 있어 19번을 돌리면 시야가 같이 돈다). 최대 --pan_iter 번, --pan_tol 이내면 끝.
              19번이 50°C 이상이면 건너뜀. 19번은 그 자리에 토크가 걸린 채로 남는다
  * 허용 오차(--tol_*)와 '명령 대비 실제' 비율(--*_gain)은 실물 시험으로 정한다 (지금 값은 시뮬 기준 시작값)

부호 (watch 로 꼭 확인)
  x   : 태그가 카메라 오른쪽이면 + -> 몸을 오른쪽으로 (옆 명령 -)
  yaw : 몸이 판 정면보다 왼쪽을 보고 있으면 + -> 오른쪽으로 돌기 (회전 명령 -)
  반대로 나오면 --x_sign -1 / --yaw_sign -1

기록: logs/align_<시각>.csv (재기마다), logs/align_summary.csv (실행마다 한 줄), logs/align_<시각>.jpg
"""
import argparse
import csv
import json
import math
import os
import statistics
import sys
import threading
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from big_marker_lead import DEF_K, TagDetector, Viewer, to_bgr  # noqa: E402

TARGET_FILE = os.path.join(HERE, "align_target.json")


def tag_pose(corners, L, K, x_sign=1.0, yaw_sign=1.0):
    """작은 태그 -> (x 좌우 m, z 거리 m, yaw 도). 카메라 좌표: x 오른쪽, y 아래, z 앞."""
    fx, fy, cx, cy = K
    h = L / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)
    Km = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], np.float64)
    flag = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)
    ok, rv, tv = cv2.solvePnP(obj, corners, Km, None, flags=flag)
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rv)
    nrm = R[:, 2]                       # 태그 면에서 카메라 쪽으로 나오는 방향
    t = np.asarray(tv).ravel()
    yaw = math.degrees(math.atan2(-nrm[0], -nrm[2]))   # 몸이 판 정면보다 왼쪽을 보면 +
    return x_sign * float(t[0]), float(t[2]), yaw_sign * yaw


class Cam:
    """카메라 구독. 최신 태그 자세를 모아 둔다."""

    def __init__(self, node, a):
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from sensor_msgs.msg import Image, CameraInfo
        self.a = a
        self.K = list(DEF_K)
        self.det = TagDetector()
        self.lock = threading.Lock()
        self.samples = []               # (t, x, z, yaw)
        self.last_img_t = None
        self.last_img = None
        self.viewer = None if a.no_view else Viewer(a.view_port)
        for rel in (ReliabilityPolicy.BEST_EFFORT, ReliabilityPolicy.RELIABLE):
            q = QoSProfile(reliability=rel, history=HistoryPolicy.KEEP_LAST, depth=2)
            node.create_subscription(Image, a.color_topic, self.cb_img, q)
            node.create_subscription(CameraInfo, a.color_topic.rsplit("/", 1)[0] + "/camera_info", self.cb_info, q)

    def cb_info(self, m):
        if m.k[0] > 0:
            self.K[:] = [m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height]

    def cb_img(self, m):
        try:
            img = to_bgr(m)
        except ValueError:
            return
        now = time.monotonic()
        h, w = img.shape[:2]
        sx, sy = w / self.K[4], h / self.K[5]
        Kc = (self.K[0] * sx, self.K[1] * sy, self.K[2] * sx, self.K[3] * sy)
        pose = big = None
        for tid, c in self.det.detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)):
            if tid == self.a.small_id and pose is None:
                pose = tag_pose(c, self.a.small_len, Kc, self.a.x_sign, self.a.yaw_sign)
                cv2.polylines(img, [c.astype(np.int32)], True, (255, 0, 255), 2)
            elif tid == self.a.big_id and big is None:
                big = tag_pose(c, self.a.big_len, Kc, self.a.x_sign, self.a.yaw_sign)
                cv2.polylines(img, [c.astype(np.int32)], True, (0, 255, 0), 2)
        with self.lock:
            self.last_img_t, self.last_img = now, img
            if pose is not None:
                # (t, x, z, 작은 태그 yaw, 큰 태그 yaw 또는 nan)
                self.samples.append((now,) + pose + ((big[2] if big else float("nan")),))
                self.samples = self.samples[-400:]
        if self.viewer and self.viewer.ok:
            self.viewer.put(img)

    def collect(self, node, secs):
        import rclpy
        t0 = time.monotonic()
        while time.monotonic() - t0 < secs:
            rclpy.spin_once(node, timeout_sec=0.02)
        with self.lock:
            return [p for p in self.samples if p[0] >= t0]

    def measure(self, node, secs, yaw_src=None):
        """secs 동안 중앙값 (x, z, yaw, 개수, yaw_src). 못 보면 None.
        yaw_src: 'big' | 'small' | None(큰 태그가 절반 넘게 보이면 big)"""
        s = self.collect(node, secs)
        if len(s) < 3:
            return None
        bigs = [p[4] for p in s if not math.isnan(p[4])]
        if yaw_src is None:
            yaw_src = "big" if len(bigs) >= len(s) / 2 else "small"
        if yaw_src == "big":
            if len(bigs) < 3:
                return None
            yaw = statistics.median(bigs)
        else:
            yaw = statistics.median(p[3] for p in s)
        return (statistics.median(p[1] for p in s), statistics.median(p[2] for p in s), yaw, len(s), yaw_src)


def plan(meas, tgt, a):
    """재 값 -> (이름, 오차, (vx, vy, wz), 시간) 또는 ("ok"|"too_close", ...)."""
    x, z, yaw = meas[0], meas[1], meas[2]
    ex, ez, eyaw = x - tgt["x"], z - tgt["z"], yaw - tgt["yaw"]
    if abs(eyaw) > a.tol_yaw:
        wz = -math.copysign(a.wz, eyaw)                       # 왼쪽을 보고 있으면(+) 오른쪽으로(-)
        t = math.radians(abs(eyaw)) / (a.wz * a.wz_gain) * a.pulse_scale
        return "각도", eyaw, (0.0, 0.0, wz), t
    if abs(ex) > a.tol_x:
        vy = -math.copysign(a.vy, ex)                         # 태그가 오른쪽(+)이면 몸을 오른쪽으로(-)
        t = abs(ex) / (a.vy * a.vy_gain) * a.pulse_scale
        return "좌우", ex, (0.0, vy, 0.0), t
    if ez > a.tol_z:
        t = ez / (a.vx * a.vx_gain) * a.pulse_scale
        return "거리", ez, (a.vx, 0.0, 0.0), t
    if ez < -a.tol_z:
        return "too_close", ez, (0.0, 0.0, 0.0), 0.0
    return "ok", 0.0, (0.0, 0.0, 0.0), 0.0


def pan19(node, cam, a, wait):
    """팔 19번을 돌려 작은 태그를 화면 가운데(x 0)에 맞춘다. 결과 문자열을 돌려준다.
    19번 yaw = +0.24(p-500)도, 왼쪽 +. 태그가 오른쪽(x +)이면 오른쪽으로 = 19번 값을 줄인다."""
    import rclpy
    from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition, GetBusServoCmd
    from ros_robot_controller_msgs.srv import GetBusServoState
    pub = node.create_publisher(ServosPosition, "/ros_robot_controller/bus_servo/set_position", 1)
    cli = node.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
    if not cli.wait_for_service(timeout_sec=3):
        return "서보 노드 없음"
    req = GetBusServoState.Request(); req.cmd = [GetBusServoCmd(id=19, get_position=1, get_temperature=1)]
    f = cli.call_async(req); rclpy.spin_until_future_complete(node, f, timeout_sec=1.0); s = f.result()
    if not (s and s.success and s.state and len(s.state[0].position)):
        return "19번 응답 없음"
    p = s.state[0].position[-1]
    tc = (list(s.state[0].temperature) or [0])[-1]
    if tc >= 50:
        return f"{tc}°C 라 건너뜀"

    def settle():
        # 19번은 목표 4칸 앞에서 멈춰 계속 밀다가 35초 만에 50°C (2026-12-13, hold19_test).
        # 멈춘 실제 위치를 다시 명령해 차이를 0으로 -> 잡고 있어도 안 데워짐
        r = GetBusServoState.Request(); r.cmd = [GetBusServoCmd(id=19, get_position=1)]
        f2 = cli.call_async(r); rclpy.spin_until_future_complete(node, f2, timeout_sec=1.0); s2 = f2.result()
        if s2 and s2.success and s2.state and len(s2.state[0].position):
            m2 = ServosPosition(); m2.duration = 0.2
            m2.position = [ServoPosition(id=19, position=int(s2.state[0].position[-1]))]
            pub.publish(m2)

    try:
        return _pan_loop(node, cam, a, wait, pub, p)
    finally:
        settle()


def _pan_loop(node, cam, a, wait, pub, p):
    from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition
    for k in range(a.pan_iter + 1):
        m = cam.measure(node, a.measure_s, "small")
        if m is None:
            return f"태그 안 보임 (19번 {p})"
        x, z = m[0], m[1]
        print(f"[pan19 {k}] 19번 {p}, 태그 x {x * 100:+.1f} cm (거리 {z * 100:.1f} cm)", flush=True)
        if abs(x) <= a.pan_tol:
            return f"맞음 (19번 {p}, x {x * 100:+.1f} cm)"
        if k == a.pan_iter:
            break
        # 카메라가 19번 축보다 앞에 있어 같은 각도에 화면이 더 많이 돈다 (실측: +8.0 -> -1.1 cm) -> 0.85 만큼만
        dp = -0.85 * math.degrees(math.atan2(x, z)) / 0.24
        p = int(round(max(500 - a.pan_max, min(500 + a.pan_max, p + dp))))
        msg = ServosPosition(); msg.duration = 0.6
        msg.position = [ServoPosition(id=19, position=p)]
        pub.publish(msg)
        wait(0.6 + a.settle_s)
    return f"{a.pan_iter}번 해도 x {x * 100:+.1f} cm (19번 {p})"


def fmt(meas, tgt=None):
    x, z, yaw, n, src = meas
    s = f"x {x * 100:+.1f} cm  z {z * 100:.1f} cm  yaw {yaw:+.1f}° ({'큰' if src == 'big' else '작은'} 태그)  ({n}장)"
    if tgt:
        s += f"  | 목표와 차이 x {(x - tgt['x']) * 100:+.1f} cm  z {(z - tgt['z']) * 100:+.1f} cm  yaw {yaw - tgt['yaw']:+.1f}°"
    return s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=["watch", "noise", "teach", "calib", "align", "pan"], default="watch",
                    help="pan: 걷지 않고 19번 맞춤만 (앉은 채로 시험)")
    ap.add_argument("--small_id", type=int, default=1)
    ap.add_argument("--small_len", type=float, default=0.035, help="작은 태그 검은 사각형 한 변 [m]")
    ap.add_argument("--big_id", type=int, default=2)
    ap.add_argument("--big_len", type=float, default=0.15, help="큰 태그 검은 사각형 한 변 [m]")
    ap.add_argument("--secs", type=float, default=30.0, help="noise 모드 재는 시간")
    ap.add_argument("--axis", choices=["vy", "wz", "vx"], default="vy", help="calib: 어떤 명령")
    ap.add_argument("--cmd", type=float, default=0.05, help="calib: 명령 크기 (vy m/s + 왼쪽, wz rad/s + 왼쪽, vx m/s)")
    ap.add_argument("--dur", type=float, default=2.0, help="calib: 명령 시간 [s]")
    ap.add_argument("--color_topic", default="/depth_cam/rgb/image_raw")
    ap.add_argument("--out_topic", default="/aruco_stop/cmd")
    ap.add_argument("--finish_topic", default="/aruco_stop/finish")
    ap.add_argument("--finish", action="store_true", help="끝나면 deploy_safe 에 finish 를 보내 앉게 함")
    ap.add_argument("--center", action="store_true",
                    help="목표 = 태그가 화면 가운데(x 0) + 판 정면(yaw 0). 거리는 --z_target, 없으면 teach 값")
    ap.add_argument("--z_target", type=float, default=None, help="목표 거리 [m] (--center 와 같이)")
    ap.add_argument("--x_sign", type=float, default=1.0)
    ap.add_argument("--yaw_sign", type=float, default=1.0)
    # 허용 오차 (실물 시험으로 정할 것)
    ap.add_argument("--tol_x", type=float, default=0.02, help="좌우 허용 [m]")
    ap.add_argument("--tol_z", type=float, default=0.02, help="거리 허용 [m]")
    ap.add_argument("--tol_yaw", type=float, default=3.0, help="각도 허용 [도]")
    # 보정 명령 (작게)
    ap.add_argument("--vx", type=float, default=0.05)
    ap.add_argument("--vy", type=float, default=0.05)
    ap.add_argument("--wz", type=float, default=0.25)
    # 명령 대비 실제 비율 (시뮬: 옆 0.1->0.11, 돌기 0.4->0.26, 앞은 약 0.9). 실물 시험으로 바꿀 것
    ap.add_argument("--vx_gain", type=float, default=0.9)
    ap.add_argument("--vy_gain", type=float, default=1.1)
    ap.add_argument("--wz_gain", type=float, default=0.65)
    ap.add_argument("--pulse_scale", type=float, default=0.8, help="계산한 시간의 이 비율만 움직임 (지나치지 않게)")
    ap.add_argument("--min_pulse", type=float, default=0.5)
    ap.add_argument("--max_pulse", type=float, default=2.5)
    ap.add_argument("--settle_s", type=float, default=1.0, help="움직인 뒤 기다리는 시간")
    ap.add_argument("--measure_s", type=float, default=1.0, help="재는 시간 (중앙값)")
    ap.add_argument("--max_iter", type=int, default=6)
    ap.add_argument("--max_time", type=float, default=30.0)
    ap.add_argument("--pan19", action="store_true", help="몸 보정 뒤 19번으로 태그를 화면 가운데에 맞춤")
    ap.add_argument("--pan_tol", type=float, default=0.005, help="19번 맞춤 허용 [m]")
    ap.add_argument("--pan_iter", type=int, default=3)
    ap.add_argument("--pan_max", type=int, default=120, help="19번을 500에서 최대 몇 칸까지 (1칸 0.24도)")
    ap.add_argument("--view_port", type=int, default=8090)
    ap.add_argument("--no_view", action="store_true")
    a = ap.parse_args()

    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool
    rclpy.init()
    node = rclpy.create_node("align_marker")
    cam = Cam(node, a)
    pub = node.create_publisher(Twist, a.out_topic, 10)
    fin = node.create_publisher(Bool, a.finish_topic, 10)
    cmd = {"v": (0.0, 0.0, 0.0), "on": a.mode in ("align", "calib")}

    def tick():                          # 20 Hz 로 지금 명령을 계속 보냄 (deploy_safe 가 끊김으로 끝내지 않게)
        if cmd["on"]:
            m = Twist(); m.linear.x, m.linear.y, m.angular.z = cmd["v"]; pub.publish(m)
    node.create_timer(0.05, tick)

    def wait(secs):
        t0 = time.monotonic()
        while time.monotonic() - t0 < secs:
            rclpy.spin_once(node, timeout_sec=0.02)

    tgt = None
    if os.path.exists(TARGET_FILE):
        tgt = json.load(open(TARGET_FILE))
    if a.center and a.mode != "teach":
        z = a.z_target if a.z_target is not None else (tgt["z"] if tgt else None)
        if z is None:
            sys.exit("[center] 거리 목표가 없음: --z_target 0.38 처럼 주거나 teach 먼저")
        tgt = {"x": 0.0, "z": z, "yaw": 0.0, "yaw_src": "small"}
    print(f"[align] 모드 {a.mode}, 목표 {tgt if tgt else '없음 (teach 먼저)'}", flush=True)

    os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    rows, result, it = [], "", 0
    t_start = time.monotonic()
    try:
        if a.mode == "pan":
            print(f"[pan] {pan19(node, cam, a, wait)}", flush=True)
        elif a.mode == "watch":
            while rclpy.ok():
                m = cam.measure(node, 0.5, tgt.get("yaw_src") if tgt else None)
                if m is None:
                    print("[watch] 작은 태그 안 보임", flush=True)
                    continue
                line = fmt(m, tgt)
                if tgt:
                    name, err, v, t = plan(m, tgt, a)
                    if name not in ("ok", "too_close"):
                        line += f"  -> {name}: 명령 {v} {min(max(t, a.min_pulse), a.max_pulse):.1f}s"
                    else:
                        line += f"  -> {'맞음' if name == 'ok' else '목표보다 가까움'}"
                print("[watch] " + line, flush=True)
        elif a.mode == "noise":
            print(f"[noise] {a.secs:.0f}초 재는 중 (로봇 · 판 움직이지 말 것)", flush=True)
            s = cam.collect(node, a.secs)
            if len(s) < 10:
                sys.exit("[noise] 작은 태그가 거의 안 보임")
            def st(vals, unit, k=1.0):
                vals = [v * k for v in vals]
                return (f"평균 {statistics.mean(vals):+.2f}{unit}  흔들림(표준편차) {statistics.pstdev(vals):.2f}{unit}  "
                        f"범위 {min(vals):+.2f}~{max(vals):+.2f}")
            print(f"[noise] {len(s)}장", flush=True)
            print("  x (좌우)   " + st([p[1] for p in s], " cm", 100), flush=True)
            print("  z (거리)   " + st([p[2] for p in s], " cm", 100), flush=True)
            print("  yaw 작은   " + st([p[3] for p in s], "°"), flush=True)
            bigs = [p[4] for p in s if not math.isnan(p[4])]
            if len(bigs) >= 10:
                print(f"  yaw 큰     " + st(bigs, "°") + f"  ({len(bigs)}장)", flush=True)
            else:
                print("  yaw 큰     안 보임 (각도는 작은 태그로 재게 됨)", flush=True)
            print("  -> 1초 중앙값의 흔들림은 대략 위 흔들림의 1/3. 허용 오차는 그 3배 이상으로 잡을 것", flush=True)
        elif a.mode == "calib":
            v = {"vy": (0.0, a.cmd, 0.0), "wz": (0.0, 0.0, a.cmd), "vx": (abs(a.cmd), 0.0, 0.0)}[a.axis]
            cmd["v"] = (0.0, 0.0, 0.0)
            wait(a.settle_s)
            m0 = cam.measure(node, a.measure_s)
            if m0 is None:
                sys.exit("[calib] 태그 안 보임")
            print(f"[calib] 전: {fmt(m0)}", flush=True)
            print(f"[calib] 명령 {v} {a.dur:.1f}s", flush=True)
            cmd["v"] = v
            wait(a.dur)
            cmd["v"] = (0.0, 0.0, 0.0)
            wait(a.settle_s)
            m1 = cam.measure(node, a.measure_s, m0[4])
            if m1 is None:
                sys.exit("[calib] 움직인 뒤 태그 안 보임")
            print(f"[calib] 후: {fmt(m1)}", flush=True)
            if a.axis == "vy":       # 몸이 왼쪽(+)으로 d 가면 태그 x 는 +d
                actual, want, unit = m1[0] - m0[0], a.cmd * a.dur, "m"
            elif a.axis == "wz":     # 몸이 왼쪽(+)으로 돌면 yaw +
                actual, want, unit = math.radians(m1[2] - m0[2]), a.cmd * a.dur, "rad"
            else:                    # 앞으로 d 가면 z 는 -d
                actual, want, unit = -(m1[1] - m0[1]), abs(a.cmd) * a.dur, "m"
            gain = actual / want if want else float("nan")
            print(f"[calib] 명령대로면 {want:+.3f} {unit}, 실제 {actual:+.3f} {unit} -> {a.axis}_gain = {gain:.2f}", flush=True)
            if gain < 0:
                print("[calib] gain 이 음수: 부호(--x_sign / --yaw_sign)가 반대일 수 있음", flush=True)
            cp = os.path.join(HERE, "logs", "calib.csv")
            new = not os.path.exists(cp)
            with open(cp, "a", newline="") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(["stamp", "axis", "cmd", "dur", "want", "actual", "gain"])
                w.writerow([stamp, a.axis, a.cmd, a.dur, f"{want:.4f}", f"{actual:.4f}", f"{gain:.3f}"])
        elif a.mode == "teach":
            print("[teach] 2초 재는 중 (로봇 움직이지 말 것)", flush=True)
            m = cam.measure(node, 2.0)
            if m is None:
                sys.exit("[teach] 작은 태그가 안 보임. 카메라 · 태그 위치 확인")
            json.dump({"x": m[0], "z": m[1], "yaw": m[2], "n": m[3], "yaw_src": m[4], "time": stamp},
                      open(TARGET_FILE, "w"), indent=1)
            print(f"[teach] 저장 {TARGET_FILE}: {fmt(m)}", flush=True)
        else:
            if tgt is None:
                sys.exit("[align] 목표가 없음. 먼저 --mode teach")
            while True:
                if time.monotonic() - t_start > a.max_time:
                    result = f"시간 초과 {a.max_time:.0f}s"; break
                cmd["v"] = (0.0, 0.0, 0.0)
                wait(a.settle_s)
                m = cam.measure(node, a.measure_s, tgt.get("yaw_src", "small"))
                for _ in range(4):   # 멈춘 직후 카메라(cam_track)가 작은 태그에 맞추느라 흔들려 1초에 3장도 못 잡은 적 있음 (2026-12-14)
                    if m is not None:
                        break
                    print("[align] 작은 태그 덜 잡힘 -> 다시 잼", flush=True)
                    m = cam.measure(node, a.measure_s, tgt.get("yaw_src", "small"))
                if m is None:
                    result = f"태그 안 보임 (각도 기준: {tgt.get('yaw_src', 'small')} 태그)"; break
                name, err, v, t = plan(m, tgt, a)
                rows.append([f"{time.monotonic() - t_start:.2f}", it, f"{m[0]:.4f}", f"{m[1]:.4f}", f"{m[2]:.2f}", m[3], name,
                             f"{v[0]:.3f}", f"{v[1]:.3f}", f"{v[2]:.3f}", f"{t:.2f}"])
                print(f"[align {it}] {fmt(m, tgt)}", flush=True)
                if name == "ok":
                    result = "맞음"; break
                if name == "too_close":
                    result = f"목표보다 {abs(err) * 100:.1f} cm 가까움 (후진 안 함)"; break
                if it >= a.max_iter:
                    result = f"보정 {a.max_iter}번 해도 안 맞음 ({name} {err:+.3f})"; break
                t = min(max(t, a.min_pulse), a.max_pulse)
                print(f"[align {it}] {name} 보정: 명령 {v} {t:.1f}s", flush=True)
                cmd["v"] = v
                wait(t)
                cmd["v"] = (0.0, 0.0, 0.0)
                it += 1
            print(f"[align] 끝: {result}", flush=True)
            if a.pan19 and not result.startswith("태그 안 보임"):
                result += " / 19번: " + pan19(node, cam, a, wait)
                print(f"[align] {result}", flush=True)
    except KeyboardInterrupt:
        result = result or "Ctrl+C"
        print("\n[align] Ctrl+C -> 정지", flush=True)
    finally:
        cmd["v"] = (0.0, 0.0, 0.0)
        if a.mode == "calib":
            wait(0.3)
            if a.finish:
                for _ in range(5):
                    fin.publish(Bool(data=True)); wait(0.05)
            cmd["on"] = False
        if a.mode == "align":
            # 마지막 상태 사진 + 기록
            try:
                with cam.lock:
                    img = None if cam.last_img is None else cam.last_img.copy()
                if img is not None:
                    cv2.imwrite(os.path.join(HERE, "logs", f"align_{stamp}.jpg"), img)
                with open(os.path.join(HERE, "logs", f"align_{stamp}.csv"), "w", newline="") as f:
                    w = csv.writer(f)
                    w.writerow(["t", "iter", "x", "z", "yaw", "n", "action", "vx", "vy", "wz", "pulse_s"])
                    w.writerows(rows)
                sp = os.path.join(HERE, "logs", "align_summary.csv")
                new = not os.path.exists(sp)
                last = rows[-1] if rows else [""] * 11
                with open(sp, "a", newline="") as f:
                    w = csv.writer(f)
                    if new:
                        w.writerow(["stamp", "result", "iters", "time_s", "final_x", "final_z", "final_yaw",
                                    "target_x", "target_z", "target_yaw"])
                    w.writerow([stamp, result, it, f"{time.monotonic() - t_start:.1f}", last[2], last[3], last[4],
                                f"{tgt['x']:.4f}" if tgt else "", f"{tgt['z']:.4f}" if tgt else "", f"{tgt['yaw']:.2f}" if tgt else ""])
            except Exception as e:
                print(f"[기록 실패] {e}", flush=True)
            # 0 을 조금 더 보내고, 원하면 끝내기 신호
            wait(0.5)
            if a.finish:
                for _ in range(5):
                    fin.publish(Bool(data=True)); wait(0.05)
                print("[align] finish 보냄 -> deploy_safe 가 천천히 앉음", flush=True)
            cmd["on"] = False
        if cam.viewer:
            cam.viewer.close()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
