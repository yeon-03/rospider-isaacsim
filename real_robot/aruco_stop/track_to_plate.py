#!/usr/bin/env python3
"""track_to_plate.py - 마커를 따라가며(트래킹) 용접판 앞까지 가서 멈춘다. 강화학습 보행에 명령만 보낸다.

단계
  1. 큰 태그(ID 2): 방향을 맞추며 걷는다.
       - 큰 태그를 놓치면 IMU 방향 그대로 --lost_hold_s 초까지 직진 (계단 버티기). 그래도 없으면 정지.
  2. 작은 태그(ID 1)가 --switch_frames 프레임 연속 보이면 (큰 태그가 보이든 말든) 작은 태그 단계로 넘어간다.
  3. 작은 태그 단계: 작은 태그 쪽으로 방향을 맞추며 걷는다. --slow_m 부터 천천히.
       - 작은 태그 거리(최근 3프레임 중앙값)가 --stop_m 이하  -> 정지  [도착]
       - 작은 태그를 --lost_grace_s 넘게 놓침              -> 그 자리에서 바로 정지 (더 직진 안 함) [놓침정지]
       - 작은 태그 단계가 --small_timeout_s 를 넘김         -> 정지 [시간초과]
     세 경우 모두 이어서 보정 코드를 돌리면 된다.
결과는 ~/aruco_stop/logs/track_result.txt (마지막 한 줄) 와 track_summary.csv (누적) 에 남는다.

모드: --mode watch (안 움직임, 거리만 표시) / --mode run (걷기 명령 보냄)
화면: 노트북 브라우저 http://192.168.149.1:8090
"""
import argparse, math, os, sys, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import cv2
import numpy as np

DEF_K = (418.258, 419.129, 326.029, 189.92, 640, 400)


class TagDetector:
    def __init__(self):
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        new = hasattr(cv2.aruco, "ArucoDetector")
        p = cv2.aruco.DetectorParameters() if new else cv2.aruco.DetectorParameters_create()
        if hasattr(p, "aprilTagQuadDecimate"):
            p.aprilTagQuadDecimate = 1.0
        p.minMarkerPerimeterRate = 0.01
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.d, self.p = d, p
        self.det = cv2.aruco.ArucoDetector(d, p) if new else None

    def detect(self, gray):
        if self.det is not None:
            c, ids, _ = self.det.detectMarkers(gray)
        else:
            c, ids, _ = cv2.aruco.detectMarkers(gray, self.d, parameters=self.p)
        out = []
        if ids is not None:
            for cc, i in zip(c, ids.ravel()):
                out.append((int(i), cc.reshape(4, 2).astype(np.float64)))
        return out


def tag_geometry(corners, L, K):
    """(중심 x px, 한 변 px, 거리 z m)"""
    fx, fy, cx, cy = K
    side = float(np.mean([np.linalg.norm(corners[i] - corners[(i + 1) % 4]) for i in range(4)]))
    u = float(corners[:, 0].mean())
    z = fx * L / max(side, 1e-6)
    h = L / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)
    Km = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], np.float64)
    try:
        flag = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)
        ok, _, tv = cv2.solvePnP(obj, corners, Km, None, flags=flag)
        zz = float(np.asarray(tv).ravel()[2]) if ok else -1.0
        if zz > 0:
            z = zz
    except cv2.error:
        pass
    return u, side, z


class Lead:
    """프레임마다 (big, small) -> (vx, wz). big/small: None 또는 (u, side, z). ROS 없이 테스트 가능."""

    def __init__(self, a, cx=320.0):
        self.a, self.cx = a, cx
        self.state = "WAIT"            # WAIT GO HOLD SMALL | DONE FAIL
        self.t0 = None
        self.last_big_t = None
        self.small_cnt = 0
        self.small_t0 = None
        self.last_small_t = None
        self.zs = []
        self.small_z = None
        self.wz = 0.0
        self.msg = ""
        self.reason = ""

    def _turn(self, u, fx):
        a = self.a
        bearing = math.atan2(u - self.cx, fx)
        target = max(-a.wz_max, min(a.wz_max, -a.k_turn * bearing))
        self.wz = a.wz_smooth * self.wz + (1 - a.wz_smooth) * target
        return bearing

    def _end(self, state, reason, msg):
        self.state, self.reason, self.msg = state, reason, msg
        return 0.0, 0.0

    def step(self, t, big, small, fx):
        a = self.a
        if self.t0 is None:
            self.t0 = t
        el = t - self.t0
        if self.state in ("DONE", "FAIL"):
            return 0.0, 0.0
        if el > a.max_run_s:
            return self._end("FAIL", "전체시간초과", f"전체 시간 {a.max_run_s:.0f}s 초과")

        if self.state == "SMALL":
            return self._small(t, small, fx, big)

        # 작은 태그가 연속으로 보이면 작은 태그 단계로 (큰 태그 상관없이)
        self.small_cnt = self.small_cnt + 1 if (small is not None and small[2] <= a.switch_max_m) else 0
        if el >= a.start_delay and self.small_cnt >= a.switch_frames:
            self.state, self.small_t0, self.last_small_t = "SMALL", t, t
            print(f"[전환] 작은 태그 {small[2]:.2f} m -> 작은 태그 따라가기 (정지 {a.stop_m:.2f} m)", flush=True)
            return self._small(t, small, fx, big)

        if el < a.start_delay:
            self.state = "WAIT"
            if big is not None:
                self.last_big_t = t
            self.msg = f"출발 대기 {a.start_delay - el:.1f}s"
            return 0.0, 0.0

        if big is not None:
            u, side, z = big
            self.last_big_t = t
            b = self._turn(u, fx)
            self.state = "GO"
            self.msg = f"큰 태그 {z:.2f} m  방향 {math.degrees(b):+.1f}°  ({side:.0f}px)"
            return a.speed, self.wz

        if self.last_big_t is None:
            if el > a.start_delay + a.search_s:
                return self._end("FAIL", "큰태그못찾음", "큰 태그를 한 번도 못 봄")
            self.state, self.msg = "WAIT", "큰 태그 찾는 중 (안 움직임)"
            return 0.0, 0.0
        lost = t - self.last_big_t
        if lost <= a.lost_hold_s:
            self.wz *= 0.8
            self.state = "HOLD"
            self.msg = f"큰 태그 놓침 {lost:.1f}s -> IMU 방향으로 직진 (최대 {a.lost_hold_s:.0f}s, 작은 태그 찾는 중)"
            return a.speed, self.wz
        return self._end("FAIL", "큰태그놓침", f"큰 태그 {lost:.1f}s 놓침, 작은 태그도 없음")

    def _small(self, t, small, fx, big=None):
        a = self.a
        if t - self.small_t0 > a.small_timeout_s:
            return self._end("DONE", "시간초과", f"작은 태그 단계 {a.small_timeout_s:.0f}s 초과 -> 정지 (마지막 {self.small_z} m)")
        if small is not None:
            u, side, z = small
            self.last_small_t = t
            self.zs = (self.zs + [z])[-3:]
            zm = float(np.median(self.zs))
            self.small_z = round(zm, 3)
            if zm <= a.stop_m:
                return self._end("DONE", "도착", f"작은 태그 {zm:.3f} m <= {a.stop_m:.2f} m -> 정지")
            b = self._turn(u, fx)
            if zm >= a.slow_m:
                vx = a.speed
            else:
                f = (zm - a.stop_m) / max(a.slow_m - a.stop_m, 1e-3)
                vx = a.min_vx + (a.speed - a.min_vx) * max(0.0, min(1.0, f))
            self.state = "SMALL"
            self.msg = f"작은 태그 {zm:.3f} m  방향 {math.degrees(b):+.1f}°  ({side:.0f}px)  정지 {a.stop_m:.2f}"
            return vx, self.wz
        lost = t - self.last_small_t
        if lost > a.lost_grace_s:
            if self.small_z is not None and self.small_z <= a.near_stop_m:
                return self._end("DONE", "놓침정지", f"판 가까이서 작은 태그 놓침 -> 그 자리에서 정지 (마지막 {self.small_z} m)")
            self.state, self.small_cnt, self.zs = "GO", 0, []
            self.last_big_t = t if big is None else self.last_big_t
            print(f"[복귀] 먼 곳({self.small_z} m)에서 작은 태그 놓침 -> 큰 태그 따라가기로", flush=True)
            if big is not None:
                u, side, z = big
                self.last_big_t = t
                self._turn(u, fx)
                self.msg = f"큰 태그 {z:.2f} m (복귀)"
                return a.speed, self.wz
            self.state = "HOLD"
            self.msg = "작은 태그 놓침 -> IMU 방향으로 직진하며 다시 찾는 중"
            return a.speed, self.wz
        self.state = "SMALL"
        self.msg = f"작은 태그 잠깐 안 보임 {lost:.2f}s -> 천천히"
        return a.min_vx, self.wz * 0.5


class Viewer:
    def __init__(self, port):
        self.jpg, self.lock, v = None, threading.Lock(), self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path != "/stream":
                    self.send_response(200); self.send_header("Content-Type", "text/html"); self.end_headers()
                    self.wfile.write(b"<html><body style='margin:0;background:#111'><img src='/stream' style='width:100%'></body></html>")
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f"); self.end_headers()
                try:
                    while True:
                        with v.lock:
                            j = v.jpg
                        if j is not None:
                            self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\n\r\n" + j + b"\r\n")
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError):
                    pass

        ThreadingHTTPServer.allow_reuse_address = True
        ThreadingHTTPServer.daemon_threads = True
        try:
            self.srv = ThreadingHTTPServer(("0.0.0.0", port), H)
            threading.Thread(target=self.srv.serve_forever, daemon=True).start()
        except OSError as e:
            print(f"[화면] 포트 {port} 사용 불가 ({e})")
            self.srv = None

    def put(self, img):
        ok, j = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self.lock:
                self.jpg = j.tobytes()

    def close(self):
        if self.srv:
            self.srv.shutdown(); self.srv.server_close()


def to_bgr(m):
    enc, buf = m.encoding.lower(), np.frombuffer(m.data, np.uint8)
    if enc in ("rgb8", "bgr8"):
        img = buf.reshape(m.height, m.step)[:, : m.width * 3].reshape(m.height, m.width, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == "rgb8" else img.copy()
    if enc in ("mono8", "8uc1"):
        return cv2.cvtColor(buf.reshape(m.height, m.step)[:, : m.width], cv2.COLOR_GRAY2BGR)
    if enc in ("yuv422", "yuv422_yuy2", "yuyv"):
        img = buf.reshape(m.height, m.step)[:, : m.width * 2].reshape(m.height, m.width, 2)
        return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_YUYV)
    raise ValueError(f"모르는 영상 형식: {m.encoding}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=["watch", "run"], default="watch")
    ap.add_argument("--big_id", type=int, default=2)
    ap.add_argument("--big_len", type=float, default=0.15, help="큰 태그 검은 사각형 한 변 [m]")
    ap.add_argument("--small_id", type=int, default=1)
    ap.add_argument("--small_len", type=float, default=0.035, help="작은 태그 검은 사각형 한 변 [m]")
    ap.add_argument("--stop_m", type=float, default=0.25, help="작은 태그 거리가 이 값 이하면 정지")
    ap.add_argument("--speed", type=float, default=0.15)
    ap.add_argument("--min_vx", type=float, default=0.10, help="천천히 갈 때 속도 (정책 학습 범위 0.10~0.22)")
    ap.add_argument("--slow_m", type=float, default=0.50, help="작은 태그가 이 거리부터 천천히")
    ap.add_argument("--k_turn", type=float, default=1.2)
    ap.add_argument("--wz_max", type=float, default=0.4)
    ap.add_argument("--wz_smooth", type=float, default=0.7)
    ap.add_argument("--near_stop_m", type=float, default=0.45,
                    help="작은 태그를 이 거리 안에서 놓쳤을 때만 정지. 더 멀면 큰 태그 따라가기로 돌아감")
    ap.add_argument("--switch_frames", type=int, default=5, help="작은 태그가 몇 프레임 연속이면 넘어갈지")
    ap.add_argument("--switch_max_m", type=float, default=0.8, help="이 거리 안의 작은 태그만 인정")
    ap.add_argument("--lost_hold_s", type=float, default=4.0, help="큰 태그 놓쳐도 IMU 방향으로 직진할 시간")
    ap.add_argument("--lost_grace_s", type=float, default=0.3, help="작은 태그가 이보다 오래 안 보이면 정지 (1~2프레임 깜빡임은 무시)")
    ap.add_argument("--small_timeout_s", type=float, default=25.0)
    ap.add_argument("--start_delay", type=float, default=1.0)
    ap.add_argument("--search_s", type=float, default=5.0)
    ap.add_argument("--max_run_s", type=float, default=150.0)
    ap.add_argument("--out_topic", default="/aruco_stop/cmd")
    ap.add_argument("--color_topic", default=None)
    ap.add_argument("--view_port", type=int, default=8090)
    a = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import Image, CameraInfo
    from geometry_msgs.msg import Twist

    rclpy.init()
    node = Node("track_to_plate")
    topic = a.color_topic
    t_end = time.time() + 5
    while topic is None and time.time() < t_end:
        imgs = [n for n, ts in node.get_topic_names_and_types() if "sensor_msgs/msg/Image" in ts]
        for pref in ("/depth_cam/rgb/image_raw", "/depth_cam/color/image_raw"):
            if pref in imgs:
                topic = pref
        if topic is None:
            rclpy.spin_once(node, timeout_sec=0.2)
    if topic is None:
        sys.exit("컬러 카메라 토픽을 못 찾음. 카메라를 켰는지 확인")
    print(f"[카메라] {topic}")
    pub = node.create_publisher(Twist, a.out_topic, 10) if a.mode == "run" else None

    def send(vx, wz):
        if pub is None:
            return
        try:
            m = Twist(); m.linear.x, m.angular.z = float(vx), float(wz); pub.publish(m)
        except Exception:
            pass

    K = list(DEF_K)
    lead = Lead(a, K[2])
    det = TagDetector()
    view = None if os.environ.get("NO_VIEW") else Viewer(a.view_port)
    print(f"[화면] 노트북 브라우저에서 http://192.168.149.1:{a.view_port}")
    st = {"last_img": None, "last_print": 0.0, "done": False}

    def cb_info(m):
        if m.k[0] > 0:
            K[:] = [m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height]

    def cb_img(m):
        if st["done"]:
            return
        try:
            img = to_bgr(m)
        except ValueError as e:
            print(e); return
        now = time.monotonic(); st["last_img"] = now
        h, w = img.shape[:2]; sx, sy = w / K[4], h / K[5]
        Kc = (K[0] * sx, K[1] * sy, K[2] * sx, K[3] * sy)
        tags = det.detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        big = small = None
        for tid, c in tags:
            if tid == a.big_id and big is None:
                big = tag_geometry(c, a.big_len, Kc)
            elif tid == a.small_id and small is None:
                small = tag_geometry(c, a.small_len, Kc)
        lead.cx = Kc[2]
        if a.mode == "watch":
            vx = wz = 0.0; state = "WATCH"
            msg = "  |  ".join(f"{nm} ID{i}: " + (f"{g[2]:.2f} m, {g[1]:.0f}px" if g else "없음")
                               for nm, i, g in (("큰", a.big_id, big), ("작은", a.small_id, small)))
        else:
            vx, wz = lead.step(now, big, small, Kc[0])
            state, msg = lead.state, lead.msg
            send(vx, wz)
        if now - st["last_print"] > 0.4 or state in ("DONE", "FAIL"):
            st["last_print"] = now
            print(f"[{state:5s}] {msg}   vx {vx:+.2f} wz {wz:+.2f}", flush=True)
        for tid, c in tags:
            col = (0, 255, 0) if tid == a.big_id else (255, 0, 255) if tid == a.small_id else (128, 128, 128)
            cv2.polylines(img, [c.astype(np.int32)], True, col, 2)
        cv2.rectangle(img, (0, 0), (w, 28), (0, 0, 0), -1)
        cv2.putText(img, f"{state} vx {vx:+.2f} wz {wz:+.2f}", (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        if view: view.put(img)
        if state in ("DONE", "FAIL"):
            st["done"] = True

    for rel in (ReliabilityPolicy.BEST_EFFORT, ReliabilityPolicy.RELIABLE):
        q = QoSProfile(reliability=rel, history=HistoryPolicy.KEEP_LAST, depth=2)
        node.create_subscription(Image, topic, cb_img, q)
        node.create_subscription(CameraInfo, topic.rsplit("/", 1)[0] + "/camera_info", cb_info, q)

    code = 1
    try:
        t_start = time.monotonic()
        while rclpy.ok() and not st["done"]:
            rclpy.spin_once(node, timeout_sec=0.05)
            now, li = time.monotonic(), st["last_img"]
            if (li is None and now - t_start > 5) or (li is not None and now - li > 1.0):
                lead.state, lead.reason, lead.msg = "FAIL", "카메라끊김", "카메라 영상이 안 들어옴"
                print("[멈춤] 카메라 영상이 안 들어옴"); break
        code = 0 if (a.mode == "watch" or lead.state == "DONE") else 1
    except KeyboardInterrupt:
        print("\n[Ctrl+C] 정지"); lead.reason = "Ctrl+C"; code = 130
    finally:
        for _ in range(5):
            send(0.0, 0.0); time.sleep(0.05)
        if view: view.close()
        if a.mode == "run":
            d = os.path.expanduser("~/aruco_stop/logs"); os.makedirs(d, exist_ok=True)
            line = f"{time.strftime('%m-%d %H:%M:%S')},{lead.state},{lead.reason},{lead.small_z},{a.stop_m}"
            open(os.path.join(d, "track_result.txt"), "w").write(line + "\n")
            new = not os.path.exists(os.path.join(d, "track_summary.csv"))
            with open(os.path.join(d, "track_summary.csv"), "a") as f:
                if new:
                    f.write("시각,상태,이유,마지막작은태그거리,stop_m\n")
                f.write(line + "\n")
            print(f"[결과] {lead.state} / {lead.reason} / 마지막 작은 태그 {lead.small_z} m  -> 이제 보정 코드 실행")
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    sys.exit(code)


if __name__ == "__main__":
    main()
