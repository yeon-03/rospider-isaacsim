#!/usr/bin/env python3
"""cam_track2.py - cam_track.py 에 22번(joint4)을 더해 21번+22번 두 관절로 위아래를 맞춘다.

cam_track.py 와 다른 점
  * --tilt2_id 22 를 주면 22번도 같이 움직인다. 고개를 숙일 양(칸)을 계산한 뒤
    --split 비율만큼 22번에, 나머지를 21번에 나눠 준다 (기본 0.5 = 반반).
    한쪽이 범위 끝에 닿으면 남는 양을 다른 쪽이 맡는다.
  * 21번(joint3)과 22번(joint4)은 둘 다 -y 축(앞뒤 숙임)이고 카메라는 link4 에 붙어 있어
    두 관절 각도의 합이 카메라 각도가 된다 (URDF 기준).
  * --split 0 --range2_ticks 0 이면 22번은 처음 위치에 토크로 고정만 한다.
  * --tilt2_id 를 안 주면 cam_track.py 와 똑같이 동작한다.
  * --mode check 는 21번, 22번을 하나씩 움직여 각각의 부호를 알려 준다.
  * 22번도 서보 1칸 = 0.24도로 가정 (21번과 같은 종류일 때 맞음. 미확인).

----- 아래는 cam_track.py 원래 설명 -----
cam_track.py - 카메라가 태그를 알아서 보도록 팔 서보로 위아래(필요하면 좌우)를 맞춘다.

왜: 카메라 각도를 손으로 맞추면 멀리(큰 태그)와 가까이(작은 태그)를 둘 다 보기 어렵다.
    이 노드는 태그가 화면 정해진 높이에 오도록 21번(위아래) 서보를 계속 움직인다.
    big_marker_lead.py / course_run.sh 와 따로, 같이 켜 두면 된다 (두 코드는 서로 안 건드림).

무엇을 보나
  * 작은 태그(ID 1)가 보이면 작은 태그를 화면 가운데(--y_small) 높이에 둔다.
  * 작은 태그가 없고 큰 태그(ID 2)만 보이면 큰 태그를 화면 위쪽(--y_big)에 둔다.
    -> 아래쪽에 용접판(작은 태그)이 들어올 자리를 남겨 둔다.
  * 둘 다 안 보이면 그 자리에서 멈춰 기다린다 (--lost_home_s 지나면 처음 각도로 천천히 돌아감).

좌우(19번)는 기본으로 처음 위치에 고정한다. 좌우까지 움직이면 big_marker_lead.py 의
'태그가 화면 어느 쪽에 있나 -> 몸 돌리기' 계산이 틀어지므로 지금은 쓰지 않는다.

모드
  --mode check : 21번을 살짝 움직여 보고 어느 방향이 '아래'인지 알려 준다 (태그가 보여야 함). 먼저 한 번.
  --mode run   : 따라가기. Ctrl+C 로 끝내면 처음 각도로 돌아간다.

실행 전에 ros_robot_controller 가 켜져 있어야 한다 (~/rl3p/walk.sh setup) 그리고 카메라도.
"""
import argparse
import math
import sys
import time

import cv2
import numpy as np

TICK = 240.0 / 1000.0 * math.pi / 180.0          # 서보 1칸 [rad]
DEF_K = (418.258, 419.129, 326.029, 189.92, 640, 400)   # 실기 RGB (12/03 로그). camera_info 가 오면 그걸 씀


class TagDetector:
    def __init__(self):
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        p = cv2.aruco.DetectorParameters() if hasattr(cv2.aruco, "ArucoDetector") \
            else cv2.aruco.DetectorParameters_create()
        if hasattr(p, "aprilTagQuadDecimate"):
            p.aprilTagQuadDecimate = 1.0
        p.minMarkerPerimeterRate = 0.01
        self.dict, self.params = d, p
        self.det = cv2.aruco.ArucoDetector(d, p) if hasattr(cv2.aruco, "ArucoDetector") else None

    def detect(self, gray):
        if self.det is not None:
            corners, ids, _ = self.det.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dict, parameters=self.params)
        out = {}
        if ids is not None:
            for c, i in zip(corners, ids.ravel()):
                c = c.reshape(4, 2)
                out.setdefault(int(i), (float(c[:, 0].mean()), float(c[:, 1].mean())))
        return out


def to_bgr(m):
    enc = m.encoding.lower()
    buf = np.frombuffer(m.data, np.uint8)
    if enc in ("rgb8", "bgr8"):
        img = buf.reshape(m.height, m.step)[:, : m.width * 3].reshape(m.height, m.width, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == "rgb8" else img.copy()
    if enc in ("mono8", "8uc1"):
        return cv2.cvtColor(buf.reshape(m.height, m.step)[:, : m.width], cv2.COLOR_GRAY2BGR)
    if enc in ("yuv422", "yuv422_yuy2", "yuyv"):
        img = buf.reshape(m.height, m.step)[:, : m.width * 2].reshape(m.height, m.width, 2)
        return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_YUYV)
    raise ValueError(f"모르는 영상 형식: {m.encoding}")


class Tilt:
    """화면 세로 오차 -> 21번(+22번) 서보 새 위치 (ROS 없이 테스트 가능).

    off: 카메라를 '아래로' 숙인 총량 [칸]. 관절마다 pos = home + sign * (그 관절 몫).
    각 관절 몫은 ±range 와 서보 위치 0~1000 안으로 제한 (끝에 닿은 양이 쌓이지 않게).
    joints: [(id, home, sign, range), ...]  1개 또는 2개.
    """

    def __init__(self, a, joints):
        self.a = a
        self.j = joints
        self.off = 0.0
        # 관절마다 '아래로 숙임' 몫의 범위: ±range 이면서 서보 위치 0~1000 안
        self.lim = []
        for _, h, sgn, r in joints:
            lo, hi = (0 - h) * sgn, (1000 - h) * sgn
            lo, hi = min(lo, hi), max(lo, hi)
            self.lim.append((max(-r, lo), min(r, hi)))
        self.omin = sum(l for l, _ in self.lim)
        self.omax = sum(h for _, h in self.lim)
        self.last_seen = None

    def clamp_total(self, x):
        return max(self.omin, min(self.omax, x))

    def shares(self, off):
        c = lambda x, k: max(self.lim[k][0], min(self.lim[k][1], x))
        if len(self.j) == 1:
            return [c(off, 0)]
        o2 = c(off * self.a.split, 1)
        o1 = c(off - o2, 0)
        o2 = c(off - o1, 1)                       # 21번이 끝에 닿으면 남는 양을 22번이
        return [o1, o2]

    def targets(self):
        return [(i, int(round(h + s * o))) for (i, h, s, _), o in zip(self.j, self.shares(self.off))]

    def desc(self):
        return " ".join(f"{i}번 {p}" for i, p in self.targets())

    def update(self, t, tags, H, fy, cy):
        """tags: {id: (u, v)}. 새 목표 [(id, pos), ...] 와 설명 문자열."""
        a = self.a
        if a.small_id in tags:
            v, want, who = tags[a.small_id][1], a.y_small * H, f"작은 ID{a.small_id}"
            self.small_seen = t; self.small_n = getattr(self, "small_n", 0) + 1
        elif getattr(self, "small_n", 0) >= a.small_stick_n and t - self.small_seen < a.small_stick_s:
            # 멀리서 한 번 잘못 잡힌 작은 태그 때문에 멈춰 큰 태그까지 놓친 적 있음 (2.1 m, 2026-12-13) -> 여러 번 본 뒤에만
            # 작은 태그를 방금 봤으면 큰 태그로 갈아타지 않고 그대로 둔다. 둘을 오가며 위아래로 흔들다
            # 작은 태그를 놓쳐 0.53 m 에서 멈췄음 (2026-12-13)
            return self.targets(), f"작은 ID{a.small_id} 잠깐 안 보임 -> 그대로"
        elif a.big_id in tags:
            v, want, who = tags[a.big_id][1], a.y_big * H, f"큰 ID{a.big_id}"
        else:
            lost = 0.0 if self.last_seen is None else t - self.last_seen
            if self.last_seen is None or lost > a.lost_home_s:
                d = getattr(self, "sweep_dir", 1)
                self.off += d * a.max_step / 2
                if self.off >= self.omax or self.off <= self.omin:
                    self.off = self.clamp_total(self.off); self.sweep_dir = -d
                return self.targets(), f"태그 없음 {lost:.1f}s -> 위아래로 찾는 중"
            return self.targets(), f"태그 없음 {lost:.1f}s -> 그대로"
        self.last_seen = t
        err = v - want                                   # + : 태그가 원하는 높이보다 아래
        if abs(err) < a.deadband * H:
            return self.targets(), f"{who} 높이 맞음 (오차 {err:+.0f}px)"
        ang = math.atan2(err, fy)                        # 카메라를 이만큼 아래로 [rad]
        step = a.gain * ang / TICK                       # 아래로 숙일 칸 (부호는 관절별로)
        step = max(-a.max_step, min(a.max_step, step))
        self.off = self.clamp_total(self.off + step)
        edge = " (한계)" if self.off in (self.omin, self.omax) else ""
        return self.targets(), f"{who} 오차 {err:+.0f}px -> 숙임 {step:+.1f}칸{edge}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=["check", "run"], default="run")
    ap.add_argument("--tilt_id", type=int, default=21, help="위아래 서보 ID")
    ap.add_argument("--pan_id", type=int, default=19, help="좌우 서보 ID (처음 위치에 고정)")
    ap.add_argument("--pan_center", type=int, default=None, help="좌우를 이 위치로 맞추고 고정 (예: 500). 없으면 지금 위치")
    ap.add_argument("--tilt_sign", type=float, default=1.0, choices=[1.0, -1.0],
                    help="+칸이 카메라를 아래로 숙이면 1, 위로 들면 -1. --mode check 로 확인")
    ap.add_argument("--tilt2_id", type=int, default=None, help="같이 움직일 두 번째 위아래 서보 ID (예: 22). 없으면 21번만")
    ap.add_argument("--tilt2_sign", type=float, default=1.0, choices=[1.0, -1.0],
                    help="22번 +칸이 카메라를 아래로 숙이면 1, 위로 들면 -1. --mode check 로 확인")
    ap.add_argument("--split", type=float, default=0.5, help="숙일 양 중 22번 몫 (0 = 21번만, 1 = 22번만)")
    ap.add_argument("--range2_ticks", type=int, default=None, help="22번 처음 위치에서 ±몇 칸까지만 (기본: --range_ticks 와 같음)")
    ap.add_argument("--big_id", type=int, default=2)
    ap.add_argument("--small_id", type=int, default=1)
    ap.add_argument("--pan_settle_s", type=float, default=2.0, help="19번 실제 위치로 다시 맞추는 간격 [s]")
    ap.add_argument("--pan_drift", type=int, default=12, help="19번이 처음 자리에서 이 칸보다 벗어나면 되돌림")
    ap.add_argument("--small_stick_n", type=int, default=5, help="작은 태그를 이만큼 본 뒤부터 유지")
    ap.add_argument("--small_stick_s", type=float, default=2.0, help="작은 태그를 본 뒤 이 시간 동안은 큰 태그를 따라가지 않음")
    ap.add_argument("--y_big", type=float, default=0.30, help="큰 태그를 둘 화면 높이 (0 위 ~ 1 아래)")
    ap.add_argument("--y_small", type=float, default=0.50, help="작은 태그를 둘 화면 높이")
    ap.add_argument("--deadband", type=float, default=0.04, help="이만큼(화면 높이 비율) 안이면 안 움직임")
    ap.add_argument("--gain", type=float, default=0.5, help="한 번에 오차의 몇 배만큼 움직일지")
    ap.add_argument("--max_step", type=float, default=8.0, help="한 번에 최대 몇 칸 (1칸 0.24도)")
    ap.add_argument("--range_ticks", type=int, default=150, help="처음 위치에서 ±몇 칸까지만 (150칸 = 36도)")
    ap.add_argument("--rate", type=float, default=8.0, help="서보 명령 횟수 [Hz]")
    ap.add_argument("--lost_home_s", type=float, default=4.0, help="태그를 이만큼 못 보면 처음 각도로 천천히 돌아감")
    ap.add_argument("--color_topic", default=None)
    a = ap.parse_args()
    if a.range2_ticks is None:
        a.range2_ticks = a.range_ticks
    a.split = max(0.0, min(1.0, a.split))

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import Image, CameraInfo
    from ros_robot_controller_msgs.srv import GetBusServoState
    from ros_robot_controller_msgs.msg import GetBusServoCmd, ServosPosition, ServoPosition

    rclpy.init()
    n = Node("cam_track")
    pub = n.create_publisher(ServosPosition, "/ros_robot_controller/bus_servo/set_position", 1)
    cli = n.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
    if not cli.wait_for_service(timeout_sec=5.0):
        sys.exit("get_state 서비스 없음 (~/rl3p/walk.sh setup 먼저)")
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 5:
        rclpy.spin_once(n, timeout_sec=0.05)

    def read(i):
        req = GetBusServoState.Request(); c = GetBusServoCmd(); c.id = i; c.get_position = 1; req.cmd.append(c)
        f = cli.call_async(req); rclpy.spin_until_future_complete(n, f, timeout_sec=1.0); r = f.result()
        return int(r.state[0].position[-1]) if r and r.success and len(r.state) and len(r.state[0].position) else None

    def move(pairs, dur):
        m = ServosPosition(); m.duration = float(dur)
        for i, p in pairs:
            s = ServoPosition(); s.id = int(i); s.position = int(max(0, min(1000, p))); m.position.append(s)
        pub.publish(m)

    tilt0, pan0 = read(a.tilt_id), read(a.pan_id)
    if tilt0 is None:
        sys.exit(f"{a.tilt_id}번 서보 응답 없음")
    print(f"[서보] {a.tilt_id}번(위아래) {tilt0}, {a.pan_id}번(좌우) {pan0}")
    tilt2 = None
    if a.tilt2_id is not None:
        tilt2 = read(a.tilt2_id)
        if tilt2 is None:
            sys.exit(f"{a.tilt2_id}번 서보 응답 없음")
        move([(a.tilt2_id, tilt2)], 0.5)                 # 지금 자리에 토크로 고정
        print(f"[서보] {a.tilt2_id}번(위아래 2) {tilt2} 에 고정, 몫 {a.split:.2f}, 범위 ±{a.range2_ticks}")
    if pan0 is not None:
        pan_hold = a.pan_center if a.pan_center is not None else pan0
        move([(a.pan_id, pan_hold)], 1.0); time.sleep(1.3)
        # 19번은 목표 4칸 앞에서 멈춰 계속 밀다가 35초 만에 50°C (2026-12-13, hold19_test).
        # 멈춘 실제 위치를 다시 명령하면 차이 0 -> 90초 동안 온도 그대로
        got = read(a.pan_id)
        if got is not None:
            pan_hold = got; move([(a.pan_id, pan_hold)], 0.2)
        print(f"[좌우] {a.pan_id}번을 {pan_hold} 에 고정 (실제 위치로 맞춤)")

    # 카메라
    topic = a.color_topic
    t_end = time.time() + 5
    while topic is None and time.time() < t_end:
        imgs = [nm for nm, ts in n.get_topic_names_and_types() if "sensor_msgs/msg/Image" in ts]
        for pref in ("/depth_cam/rgb/image_raw", "/depth_cam/color/image_raw"):
            if pref in imgs:
                topic = pref
        if topic is None:
            cand = [x for x in imgs if ("rgb" in x or "color" in x) and "depth/" not in x]
            topic = cand[0] if cand else None
        if topic is None:
            rclpy.spin_once(n, timeout_sec=0.2)
    if topic is None:
        sys.exit("컬러 카메라 토픽을 못 찾음. 카메라를 켰는지 확인")
    print(f"[카메라] {topic}")
    K = list(DEF_K)
    st = {"tags": {}, "H": DEF_K[5], "t": None}
    det = TagDetector()

    def cb_info(m):
        if m.k[0] > 0:
            K[:] = [m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height]

    def cb_img(m):
        st["n"] = st.get("n", 0) + 1
        if st["n"] % 3:
            return
        try:
            img = to_bgr(m)
        except ValueError as e:
            print(e); return
        st["tags"] = det.detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        st["H"] = img.shape[0]; st["t"] = time.monotonic()

    for rel in (ReliabilityPolicy.BEST_EFFORT, ReliabilityPolicy.RELIABLE):
        q = QoSProfile(reliability=rel, history=HistoryPolicy.KEEP_LAST, depth=1)
        n.create_subscription(Image, topic, cb_img, q)
        n.create_subscription(CameraInfo, topic.rsplit("/", 1)[0] + "/camera_info", cb_info, q)

    def spin(sec):
        t = time.monotonic()
        while time.monotonic() - t < sec:
            rclpy.spin_once(n, timeout_sec=0.02)

    def tag_v():
        vs = []
        for _ in range(10):
            spin(0.1)
            tg = st["tags"]
            for i in (a.small_id, a.big_id):
                if i in tg:
                    vs.append(tg[i][1]); break
        return float(np.median(vs)) if vs else None

    if a.mode == "check":
        spin(1.0)
        checks = [(a.tilt_id, tilt0, "--tilt_sign")]
        if tilt2 is not None:
            checks.append((a.tilt2_id, tilt2, "--tilt2_sign"))
        for jid, home, flag in checks:
            v0 = tag_v()
            if v0 is None:
                sys.exit("태그가 안 보임. 태그가 화면에 들어오게 놓고 다시 실행")
            move([(jid, home + 30)], 0.8); spin(1.2)
            v1 = tag_v()
            move([(jid, home)], 0.8); spin(1.0)
            if v1 is None:
                sys.exit(f"{jid}번 움직인 뒤 태그를 놓침. 태그를 화면 가운데에 두고 다시")
            print(f"[확인] {jid}번 +30칸 전 태그 높이 {v0:.0f}px -> 후 {v1:.0f}px")
            if abs(v1 - v0) < 3:
                print(f"화면이 거의 안 바뀜. {jid}번이 위아래 관절이 맞는지 확인")
            elif v1 < v0:
                print(f"=> {jid}번 +칸이 카메라를 아래로 숙임. 실행할 때 {flag} 1")
            else:
                print(f"=> {jid}번 +칸이 카메라를 위로 듦. 실행할 때 {flag} -1")
        rclpy.shutdown(); return

    joints = [(a.tilt_id, tilt0, a.tilt_sign, a.range_ticks)]
    if tilt2 is not None:
        joints.append((a.tilt2_id, tilt2, a.tilt2_sign, a.range2_ticks))
    tl = Tilt(a, joints)
    homes = [(i, h) for i, h, _, _ in joints]
    period = 1.0 / a.rate
    last_print = 0.0
    print("[따라가기] 시작. 끝내려면 Ctrl+C")
    try:
        while rclpy.ok():
            t = time.monotonic()
            rclpy.spin_once(n, timeout_sec=0.0)
            if st["t"] is not None and t - st["t"] < 0.5:
                pos, msg = tl.update(t, st["tags"], st["H"], K[1] * st["H"] / K[5], K[3] * st["H"] / K[5])
            else:
                pos, msg = tl.targets(), "카메라 영상 없음 -> 그대로"
            if pos != st.get("sent"):
                move(pos, period); st["sent"] = pos
            if pan0 is not None and t - st.get("pan_t", 0.0) > a.pan_settle_s:
                # 걸으면 흔들려서 19번이 고정 위치에서 밀려나고, 그러면 다시 계속 밀며 데워짐 (05:55 47°C).
                # 몇 초마다 실제 위치를 읽어 그 자리로 다시 명령. 처음 자리에서 너무 벗어나면 되돌림
                st["pan_t"] = t
                got = read(a.pan_id)
                if got is not None and got != st.get("pan_cmd", pan_hold):
                    st["pan_cmd"] = pan_hold if abs(got - pan_hold) > a.pan_drift else got
                    move([(a.pan_id, st["pan_cmd"])], 0.2)
            if t - last_print > 0.5:
                last_print = t
                print(f"[따라가기] {tl.desc()}  {msg}", flush=True)
            spin(max(0.0, period - (time.monotonic() - t)))
    except KeyboardInterrupt:
        print("\n[끝] 처음 각도로 돌아감")
    finally:
        try:
            move(homes, 1.0); spin(1.2)
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
