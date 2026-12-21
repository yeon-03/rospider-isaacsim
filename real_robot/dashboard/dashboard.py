#!/usr/bin/env python3
"""dashboard.py - RoSpider 시연용 웹 대시보드 (ROS2 토픽을 받아 브라우저로 보여 줌)

로봇(또는 같은 와이파이·같은 ROS_DOMAIN_ID 의 노트북)에서:
  source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=10
  python3 ~/dashboard/dashboard.py            # 브라우저: http://<로봇 IP>:8765
  python3 dashboard.py --demo                 # ROS 없이 가짜 데이터로 화면만 확인

보는 것 (모두 구독만 하고, 로봇에 명령은 보내지 않음):
  /depth_cam/rgb/image_raw, /depth_cam/depth/image_raw, /depth_cam/rgb/camera_info
  /aruco_stop/cmd (Twist), /aruco_stop/finish (Bool)
  /ros_robot_controller/bus_servo/set_position (24번 33=레이저 켬, 60=끔)
  /ros_robot_controller/battery, /ros_robot_controller/imu_raw
  /rospider/servo_temps (temp_guard.py 가 내보냄. 대시보드가 서보를 직접 읽지는 않음:
                         서보를 더 읽으면 보행 코드가 응답을 놓쳐 멈춘 적 있음, 2026-12-13)
단계는 떠 있는 노드 이름으로 판단: rl3p=보행, track_to_plate=인식·접근, align_marker=위치 보정, 레이저 켜짐=용접.
위치는 대시보드가 카메라 영상에서 직접 태그(AprilTag 36h11, 큰 ID2 0.15m / 작은 ID1 0.035m)를 찾아 계산.
"""
import argparse, json, math, os, threading, time
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

# ---- 코스 (cm, 시작점 x=0, 벽 쪽이 +x, 폭 방향 y. 실제 코스와 다르면 여기만 고칠 것) ----
COURSE = {
    "L": 250, "W": 110,
    "bump": [50, 90], "pipes": [97, 110, 118], "stairs": [125, 145, 165, 185], "platform": [185, 250],
    "jig": [198, 242], "plate_x": 240, "small": {"x": 239.3, "y": 0}, "big": {"x": 256.9, "y": 0},
}
LAT_SIGN = 1          # 맵에서 좌우가 반대로 나오면 -1
BIG_ID, BIG_LEN, SMALL_ID, SMALL_LEN = 2, 0.15, 1, 0.035
DEF_K = (418.258, 419.129, 326.029, 189.92)   # camera_info 안 올 때 (track_to_plate.py 와 같은 값)
LEG_IDS, ARM_IDS, LASER_ID, LASER_ON = range(1, 19), range(19, 24), 24, 33


class Shared:
    def __init__(self):
        self.lock = threading.Lock()
        self.rgb_jpg = None; self.depth_jpg = None
        self.rgb = None; self.rgb_t = 0; self.depth_t = 0
        self.K = DEF_K
        self.s = {"stage": "대기", "nodes": [], "tags": {}, "pose": None, "trail": [], "cmd": [0, 0, 0], "cmd_t": 0,
                  "finish": False, "laser": False, "laser_t": 0, "temps": {}, "temp_limit": 50, "battery": None,
                  "imu": None, "fps": 0, "depth_mm": None, "ros": False, "t0": time.time()}

    def set(self, **kw):
        with self.lock: self.s.update(kw)

    def snap(self):
        with self.lock:
            d = dict(self.s); d["now"] = time.time()
            d["cam_ok"] = time.time() - self.rgb_t < 2; d["depth_ok"] = time.time() - self.depth_t < 2
            return d


S = Shared()


# ---------------- 태그 / 위치 ----------------
class Tags:
    def __init__(self):
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        new = hasattr(cv2.aruco, "ArucoDetector")
        p = cv2.aruco.DetectorParameters() if new else cv2.aruco.DetectorParameters_create()
        p.minMarkerPerimeterRate = 0.01
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.d, self.p = d, p
        self.det = cv2.aruco.ArucoDetector(d, p) if new else None

    def detect(self, gray):
        c, ids, _ = self.det.detectMarkers(gray) if self.det else cv2.aruco.detectMarkers(gray, self.d, parameters=self.p)
        return [] if ids is None else [(int(i), cc.reshape(4, 2).astype(np.float64)) for cc, i in zip(c, ids.ravel())]


def tag_pose(corners, L, K):
    """카메라가 태그 기준 어디 있는지: (앞 거리 m, 좌우 m, 각도 deg)."""
    fx, fy, cx, cy = K; h = L / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)
    Km = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], np.float64)
    flag = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)
    ok, rv, tv = cv2.solvePnP(obj, corners, Km, None, flags=flag)
    if not ok: return None
    R, _ = cv2.Rodrigues(rv); c = (-R.T @ tv).ravel()     # 태그 좌표계에서 카메라 위치
    yaw = math.degrees(math.atan2(float(tv[0][0]), float(tv[2][0])))
    return abs(float(c[2])), float(c[0]), yaw, float(tv[2][0])


def process_rgb(img, tags, K, stamp):
    """태그 찾고, 그림 위에 표시하고, 위치 갱신."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    found = {}
    for i, c in tags.detect(gray):
        L = BIG_LEN if i == BIG_ID else SMALL_LEN if i == SMALL_ID else None
        if L is None: continue
        r = tag_pose(c, L, K)
        if r is None: continue
        fwd, lat, yaw, z = r
        found[i] = {"z": round(z, 3), "lat": round(lat, 3), "yaw": round(yaw, 1), "px": [round(float(c[:, 0].mean())), round(float(c[:, 1].mean()))]}
        col = (60, 200, 90) if i == BIG_ID else (40, 120, 230)
        cv2.polylines(img, [c.astype(np.int32)], True, col, 3)
        cv2.putText(img, f"ID{i} {z:.2f}m", (int(c[:, 0].min()), int(c[:, 1].min()) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    # 로봇은 코스를 따라 직진만 함. 멀리 있는 큰 마커의 좌우 값은 흔들림이 커서 맵에는 안 씀(가운데 선).
    # 좌우는 판 앞(작은 마커 0.8 m 안)에서만 반영.
    pose = None
    if SMALL_ID in found and found[SMALL_ID]["z"] < 0.8:
        f = found[SMALL_ID]; pose = (COURSE["small"]["x"] - f["z"] * 100, COURSE["small"]["y"] + LAT_SIGN * f["lat"] * 100, "작은 마커")
    elif BIG_ID in found:
        f = found[BIG_ID]; pose = (COURSE["big"]["x"] - f["z"] * 100, 0.0, "큰 마커")
    with S.lock:
        S.s["tags"] = {str(k): dict(v, t=stamp) for k, v in found.items()} or {k: v for k, v in S.s["tags"].items() if stamp - v["t"] < 1.0}
        if pose:
            old = S.s["pose"]
            x, y = pose[0], pose[1]
            if old and stamp - old["t"] < 2:
                if abs(x - old["x"]) > 40: x = old["x"]          # 한 번에 40 cm 넘게 튀면 무시
                x = old["x"] * .7 + x * .3; y = old["y"] * .8 + y * .2
            x = max(0, min(COURSE["L"] + 5, x)); y = max(-COURSE["W"] / 2 + 10, min(COURSE["W"] / 2 - 10, y))
            S.s["pose"] = {"x": round(x, 1), "y": round(y, 1), "src": pose[2], "t": stamp}
            tr = S.s["trail"]
            if not tr or abs(tr[-1][0] - x) > 3 or abs(tr[-1][1] - y) > 3: tr.append([round(x, 1), round(y, 1)]); del tr[:-300]
    return img


def depth_vis(d):
    v = d.astype(np.float32); valid = v > 0
    n = np.clip((v - 150) / (3000 - 150), 0, 1)
    img = cv2.applyColorMap((255 - n * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    img[~valid] = (30, 30, 34)
    h, w = d.shape; cy, cx = h // 2, w // 2
    win = d[cy - 6:cy + 6, cx - 6:cx + 6]; win = win[win > 0]
    mm = int(np.median(win)) if win.size else None
    cv2.drawMarker(img, (cx, cy), (255, 255, 255), cv2.MARKER_CROSS, 22, 2)
    return img, mm


def enc(img, q=75):
    return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q])[1].tobytes()


# ---------------- ROS ----------------
def run_ros():
    import importlib
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import Image, CameraInfo, Imu
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool, String

    rclpy.init(); n = Node("rospider_dashboard"); S.set(ros=True)
    q = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
    tags = Tags(); latest = {"rgb": None}; frames = []

    def to_np(m):
        e = m.encoding.lower()
        if e in ("rgb8", "bgr8"):
            a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // 1)[:, :m.width * 3].reshape(m.height, m.width, 3)
            return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if e == "rgb8" else a.copy()
        if e in ("16uc1", "mono16"):
            return np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width].copy()
        if e == "32fc1":
            return (np.frombuffer(m.data, np.float32).reshape(m.height, m.width) * 1000).astype(np.uint16)
        return None

    def cb_rgb(m):
        latest["rgb"] = m

    def cb_depth(m):
        d = to_np(m)
        if d is None: return
        img, mm = depth_vis(d)
        with S.lock: S.depth_jpg = enc(img, 70); S.depth_t = time.time(); S.s["depth_mm"] = mm

    def cb_info(m):
        if m.k[0] > 0: S.K = (m.k[0], m.k[4], m.k[2], m.k[5])

    def cb_cmd(m):
        S.set(cmd=[round(m.linear.x, 3), round(m.linear.y, 3), round(m.angular.z, 3)], cmd_t=time.time())

    def cb_fin(m):
        if m.data: S.set(finish=True)

    def cb_pos(m):
        for p in m.position:
            if p.id == LASER_ID: S.set(laser=(p.position < 45), laser_t=time.time())   # 레이저 다시 끼우면 ON 값이 바뀜 (33~36)

    def cb_temps(m):
        try:
            d = json.loads(m.data); S.set(temps={str(k): v for k, v in d.get("temps", {}).items()}, temp_limit=d.get("limit", 50))
        except Exception: pass

    def cb_imu(m):
        o = m.orientation
        if abs(o.w) + abs(o.x) + abs(o.y) + abs(o.z) > 0.1:
            roll = math.degrees(math.atan2(2 * (o.w * o.x + o.y * o.z), 1 - 2 * (o.x * o.x + o.y * o.y)))
            pitch = math.degrees(math.asin(max(-1, min(1, 2 * (o.w * o.y - o.z * o.x)))))
        else:
            a = m.linear_acceleration
            roll = math.degrees(math.atan2(a.y, a.z)); pitch = math.degrees(math.atan2(-a.x, math.hypot(a.y, a.z)))
        S.set(imu=[round(roll, 1), round(pitch, 1)])

    n.create_subscription(Image, "/depth_cam/rgb/image_raw", cb_rgb, q)
    n.create_subscription(Image, "/depth_cam/depth/image_raw", cb_depth, q)
    n.create_subscription(CameraInfo, "/depth_cam/rgb/camera_info", cb_info, q)
    n.create_subscription(Twist, "/aruco_stop/cmd", cb_cmd, 10)
    n.create_subscription(Bool, "/aruco_stop/finish", cb_fin, 10)
    n.create_subscription(String, "/rospider/servo_temps", cb_temps, 10)
    n.create_subscription(Imu, "/ros_robot_controller/imu_raw", cb_imu, q)
    try:
        from ros_robot_controller_msgs.msg import ServosPosition
        n.create_subscription(ServosPosition, "/ros_robot_controller/bus_servo/set_position", cb_pos, 50)
    except ImportError:
        print("[대시보드] ros_robot_controller_msgs 없음 -> 레이저 상태 안 봄", flush=True)

    bat = {"ok": False}

    def try_battery():
        tl = dict(n.get_topic_names_and_types()).get("/ros_robot_controller/battery", [])
        if not tl: return
        pkg, _, name = tl[0].split("/")
        cls = getattr(importlib.import_module(f"{pkg}.msg"), name)

        def cb(m):
            v = float(getattr(m, "data", 0.0)); S.set(battery=round(v / 1000 if v > 100 else v, 2))
        n.create_subscription(cls, "/ros_robot_controller/battery", cb, 10); bat["ok"] = True

    def worker():   # 태그 찾기·인코딩은 따로 (콜백을 막지 않게)
        last = None
        while rclpy.ok():
            m = latest["rgb"]
            if m is None or m is last: time.sleep(0.01); continue
            last = m; img = to_np(m)
            if img is None: continue
            now = time.time(); img = process_rgb(img, tags, S.K, now)
            frames.append(now); del frames[:-30]
            with S.lock:
                S.rgb_jpg = enc(img); S.rgb_t = now
                S.s["fps"] = round((len(frames) - 1) / max(1e-3, frames[-1] - frames[0]), 1) if len(frames) > 2 else 0
    threading.Thread(target=worker, daemon=True).start()

    t_nodes = 0
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.05)
        if time.time() - t_nodes > 1.0:
            t_nodes = time.time()
            if not bat["ok"]: try_battery()
            names = sorted(set(n.get_node_names()))
            update_stage(names)


def update_stage(names):
    with S.lock:
        s = S.s; now = time.time()
        s["nodes"] = [x for x in names if x in ("rl3p", "track_to_plate", "align_marker", "temp_guard", "laser", "laser_line", "rec_episode")]
        if s["laser"]: st = "용접"
        elif "align_marker" in names: st = "위치 보정"
        elif s["finish"]: st = "앉기"
        elif "track_to_plate" in names: st = "인식"
        elif "rl3p" in names: st = "보행"
        else: st = "대기"
        if st == "대기" and s["stage"] in ("용접", "앉기"): st = "완료"
        s["stage"] = st
        if "track_to_plate" in names and s["finish"] and "align_marker" not in names: s["finish"] = False   # 새 시도


# ---------------- 데모 (ROS 없이) ----------------
def run_demo():
    tags_seen = 0; t0 = time.time()
    temps = {str(i): 34 + (i % 5) for i in range(1, 25)}
    while True:
        t = (time.time() - t0) % 70
        stages = [(6, "대기"), (30, "보행"), (40, "인식"), (52, "위치 보정"), (55, "앉기"), (66, "용접"), (70, "완료")]
        st = next(s for e, s in stages if t < e)
        x = 10 if t < 6 else min(200, 10 + (t - 6) * 6.8) if t < 40 else 200 + (t - 40) * 1.0 if t < 52 else 212
        y = 6 * math.sin(t * .5) if t < 40 else 4 * math.sin((t - 40) * 1.3) * max(0, 1 - (t - 40) / 12) if t < 52 else 0
        img = np.full((400, 640, 3), (225, 228, 232), np.uint8)
        cv2.rectangle(img, (0, 300), (640, 400), (190, 200, 205), -1)
        big = t > 20
        tagd = {}
        if big:
            s = int(30 + (x - 10) * .35); cx = 320 + int(y * 3)
            cv2.rectangle(img, (cx - s // 2, 70 - s // 2), (cx + s // 2, 70 + s // 2), (20, 20, 20), -1)
            cv2.rectangle(img, (cx - s // 2 - 3, 70 - s // 2 - 3), (cx + s // 2 + 3, 70 + s // 2 + 3), (60, 200, 90), 3)
            tagd["2"] = {"z": round((256.9 - x) / 100, 2), "lat": round(y / 100, 3), "yaw": round(y * .4, 1), "px": [cx, 70], "t": time.time()}
        if t > 36:
            cx = 320 + int(y * 8); s = int(14 + (x - 190) * .8)
            cv2.rectangle(img, (cx - s // 2, 240 - s // 2), (cx + s // 2, 240 + s // 2), (20, 20, 20), -1)
            cv2.rectangle(img, (cx - s // 2 - 3, 240 - s // 2 - 3), (cx + s // 2 + 3, 240 + s // 2 + 3), (40, 120, 230), 3)
            tagd["1"] = {"z": round((239.3 - x) / 100, 3), "lat": round(y / 100, 3), "yaw": round(y * .4, 1), "px": [cx, 240], "t": time.time()}
        cv2.putText(img, "DEMO", (12, 30), cv2.FONT_HERSHEY_SIMPLEX, .8, (120, 120, 120), 2)
        dep = np.clip((np.linspace(3000, 400, 400)[:, None] + np.zeros((1, 640))) - (x * 8), 0, 3000).astype(np.uint16)
        dimg, mm = depth_vis(dep)
        for k in temps: temps[k] = round(min(46, max(31, temps[k] + np.random.randn() * .15 + (.01 if st in ("보행", "인식") else -.01))), 1)
        cmd = [0.15, 0, round(.05 * math.sin(t), 3)] if st in ("보행", "인식") else [0.02, round(-y / 400, 3), 0] if st == "위치 보정" else [0, 0, 0]
        with S.lock:
            S.rgb_jpg = enc(img); S.depth_jpg = enc(dimg, 70); S.rgb_t = S.depth_t = time.time()
            s = S.s; s.update(stage=st, tags=tagd, cmd=cmd, cmd_t=time.time(), laser=st == "용접", temps=dict(temps), battery=round(12.3 - t * .004, 2),
                              imu=[round(2 * math.sin(t * 3), 1) if st in ("보행", "인식") else 0.3, round(8 if 25 < t < 33 else 1.0, 1)], fps=12.0, depth_mm=mm,
                              nodes=["rl3p", "temp_guard"] + (["track_to_plate"] if st == "인식" else []) + (["align_marker"] if st == "위치 보정" else []))
            if t > 20:
                s["pose"] = {"x": round(x, 1), "y": round(y, 1), "src": "작은 마커" if t > 36 else "큰 마커", "t": time.time()}
                tr = s["trail"]
                if not tr or math.hypot(tr[-1][0] - x, tr[-1][1] - y) > 2: tr.append([round(x, 1), round(y, 1)])
            else: s["pose"] = None; s["trail"] = []
        time.sleep(1 / 12)


# ---------------- HTTP ----------------
class H(BaseHTTPRequestHandler):
    def log_message(self, *a): pass

    def do_GET(self):
        p = self.path.split("?")[0]
        if p in ("/", "/index.html"):
            b = open(os.path.join(HERE, "index.html"), "rb").read()
            self.send_response(200); self.send_header("Content-Type", "text/html; charset=utf-8"); self.end_headers(); self.wfile.write(b)
        elif p == "/course.json":
            self._json(COURSE)
        elif p == "/state":
            self._json(clean(S.snap()))
        elif p == "/events":
            self.send_response(200); self.send_header("Content-Type", "text/event-stream"); self.send_header("Cache-Control", "no-cache"); self.end_headers()
            try:
                while True:
                    self.wfile.write(b"data: " + json.dumps(clean(S.snap()), ensure_ascii=False).encode() + b"\n\n"); self.wfile.flush(); time.sleep(0.2)
            except (BrokenPipeError, ConnectionResetError): pass
        elif p in ("/rgb.mjpg", "/depth.mjpg"):
            key = "rgb_jpg" if p == "/rgb.mjpg" else "depth_jpg"
            self.send_response(200); self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f"); self.end_headers()
            last = None
            try:
                while True:
                    j = getattr(S, key)
                    if j is not None and j is not last:
                        last = j
                        self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(j)).encode() + b"\r\n\r\n" + j + b"\r\n")
                    time.sleep(1 / 15)
            except (BrokenPipeError, ConnectionResetError): pass
        else:
            self.send_response(404); self.end_headers()

    def _json(self, d):
        b = json.dumps(d, ensure_ascii=False).encode()
        self.send_response(200); self.send_header("Content-Type", "application/json"); self.end_headers(); self.wfile.write(b)


def clean(d):
    d = dict(d); d["cmd_fresh"] = time.time() - d.get("cmd_t", 0) < 1.0
    return d


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--demo", action="store_true", help="ROS 없이 가짜 데이터로 화면 확인")
    a = ap.parse_args()
    srv = ThreadingHTTPServer(("0.0.0.0", a.port), H); srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"[대시보드] http://<이 컴퓨터 IP>:{a.port}  ({'데모' if a.demo else 'ROS'})", flush=True)
    try:
        run_demo() if a.demo else run_ros()
    except KeyboardInterrupt:
        pass
