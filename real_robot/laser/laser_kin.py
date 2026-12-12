"""laser_kin.py - 팔 기구학 + 레이저 직선 + 서보·카메라 입출력 (tag_line.py, laser_calib.py 가 같이 씀).

팔 식은 weld_demo/rospider_arm.py (FINDINGS.md: Hiwonder FK와 일치):
  a1 = -0.24(p20-500), a2 = a1 - 0.24(p21-500), a3 = a2 - 0.24(p22-500)  (도, 수직에서 앞으로)
  yaw = +0.24(p19-500), 22번 축(link4 원점) = (L1 sin a1 + L2 sin a2, BASE_Z + L1 cos a1 + L2 cos a2)
팔 좌표: x 앞, y 왼쪽, z 위. link4 의 z = 마지막 링크 방향.
카메라는 link4 에 붙어 있음 (URDF camera_connect_joint ...). 레이저(23·24번에 물림)도 link4 에 고정이라
'link4 에서 본 레이저 직선' 은 늘 같다 -> laser_calib.py 로 한 번 재서 ~/laser/laser_ray.json 에 저장.
"""
import json, math, os, threading, time
import numpy as np

DEG = 0.24
BASE_Z, L1, L2 = 0.195, 0.08, 0.08
PAN, J20, J21, J22, J23 = 19, 20, 21, 22, 23
LASER_ID, LASER_ON, LASER_OFF = 24, 33, 60
P20 = 500                       # 20번은 고정, 응답 없음 -> 수직 가정
RAY_FILE = os.path.expanduser("~/laser/laser_ray.json")
POSE_FILE = os.path.expanduser("~/laser/laser_pose.json")
SEAM_CM = 8.5                   # 작은 태그 중심 -> 용접선 (실측 2026-12-13)


def Rx(t): c, s = math.cos(t), math.sin(t); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
def Ry(t): c, s = math.cos(t), math.sin(t); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
def Rz(t): c, s = math.cos(t), math.sin(t); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def T(R, p):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = p; return M


def urdf(xyz, rpy):
    return T(Rz(rpy[2]) @ Ry(rpy[1]) @ Rx(rpy[0]), xyz)


# link4 -> camera_connect_link -> depth_cam_link -> depth_cam_frame(광학: x 오른쪽, y 아래, z 앞)
L4_CAM = (urdf((-0.0417060266977644, 0.0, 0.04484841187764), (0, 0, -math.pi / 2))
          @ urdf((0, 0, 0.014475), (math.pi, -math.pi / 2, -math.pi / 2))
          @ urdf((0, 0, 0), (-math.pi / 2, 0, -math.pi / 2)))


def link4(p19, p21, p22, p20=P20):
    a1 = math.radians(-DEG * (p20 - 500))
    a2 = a1 + math.radians(-DEG * (p21 - 500))
    a3 = a2 + math.radians(-DEG * (p22 - 500))
    yaw = math.radians(DEG * (p19 - 500))
    r = L1 * math.sin(a1) + L2 * math.sin(a2)
    z = BASE_Z + L1 * math.cos(a1) + L2 * math.cos(a2)
    return T(Rz(yaw) @ Ry(a3), (r * math.cos(yaw), r * math.sin(yaw), z))


def load_ray():
    """link4 좌표의 레이저 (출발점, 방향). 파일 없으면 모델값: link4 원점에서 link4 z 방향."""
    if os.path.exists(RAY_FILE):
        j = json.load(open(RAY_FILE))
        d = np.array(j["d"], float)
        return np.array(j["o"], float), d / np.linalg.norm(d), j
    return np.zeros(3), np.array([0.0, 0.0, 1.0]), None


def world_ray(p19, p21, p22, ray):
    M = link4(p19, p21, p22)
    return M[:3, :3] @ ray[0] + M[:3, 3], M[:3, :3] @ ray[1]


def miss(p19, p21, p22, ray, t):
    """목표점 t 가 레이저 직선에서 벗어난 벡터 (m)."""
    o, d = world_ray(p19, p21, p22, ray)
    v = t - o
    return v - (v @ d) * d


def solve(t, fixed, ray, p19, pv, vert=21, iters=20):
    """레이저가 점 t 를 지나는 (p19, pv) - 가우스-뉴턴 (수치 미분). 못 맞추면 None.
    vert=21 이면 pv 는 21번(22번은 fixed), vert=22 이면 pv 는 22번(21번은 fixed)."""
    def m(a, b):
        return miss(a, b, fixed, ray, t) if vert == 21 else miss(a, fixed, b, ray, t)
    x = np.array([p19, pv], float)
    for _ in range(iters):
        r = m(*x)
        if np.linalg.norm(r) < 1e-5:
            break
        J = np.zeros((3, 2))
        for k in range(2):
            dx = np.zeros(2); dx[k] = 0.5
            J[:, k] = (m(*(x + dx)) - r) / 0.5
        x = x - np.linalg.lstsq(J, r, rcond=None)[0]
    if np.linalg.norm(m(*x)) > 1e-3 or not all(20 <= v <= 980 for v in x):
        return None
    return float(x[0]), float(x[1])


# ------------------------------------------------------------------ 로봇 입출력
class IO:
    """서보 명령·읽기·19번 풀기 + 카메라(작은 태그 자세, 최신 영상)."""

    def __init__(self, name, tag_id=1, tag_len=0.035, camera=True):
        import rclpy, sys
        from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition, GetBusServoCmd, SetBusServoState, BusServoState
        from ros_robot_controller_msgs.srv import GetBusServoState
        self.rclpy, self.M = rclpy, dict(SP=ServosPosition, P=ServoPosition, C=GetBusServoCmd, SS=SetBusServoState,
                                         BS=BusServoState, G=GetBusServoState)
        rclpy.init(); self.node = n = rclpy.create_node(name)
        self.pub = n.create_publisher(ServosPosition, "/ros_robot_controller/bus_servo/set_position", 1)
        self.st = n.create_publisher(SetBusServoState, "/ros_robot_controller/bus_servo/set_state", 10)
        self.cli = n.create_client(GetBusServoState, "/ros_robot_controller/bus_servo/get_state")
        if not self.cli.wait_for_service(timeout_sec=5):
            sys.exit("서보 노드 없음: cd ~/rl3p && ./walk.sh setup")
        self.tag_id, self.tag_len = tag_id, tag_len
        self.lock = threading.Lock(); self.tags = []; self.img = None; self.img_t = 0.0
        if camera:
            import cv2
            from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
            from sensor_msgs.msg import Image, CameraInfo
            sys.path.insert(0, os.path.expanduser("~/aruco_stop"))
            from big_marker_lead import DEF_K, TagDetector, to_bgr
            self.cv2, self.K, self.det, self.to_bgr = cv2, list(DEF_K), TagDetector(), to_bgr
            for rel in (ReliabilityPolicy.BEST_EFFORT, ReliabilityPolicy.RELIABLE):
                q = QoSProfile(reliability=rel, history=HistoryPolicy.KEEP_LAST, depth=2)
                n.create_subscription(Image, "/depth_cam/rgb/image_raw", self._img, q)
                n.create_subscription(CameraInfo, "/depth_cam/rgb/camera_info", self._info, q)
        t = time.time()
        while self.pub.get_subscription_count() == 0 and time.time() - t < 5:
            rclpy.spin_once(n, timeout_sec=0.05)

    # 카메라
    def _info(self, m):
        if m.k[0] > 0:
            self.K[:] = [m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height]

    def Kmat(self, img):
        h, w = img.shape[:2]; sx, sy = w / self.K[4], h / self.K[5]
        return np.array([[self.K[0] * sx, 0, self.K[2] * sx], [0, self.K[1] * sy, self.K[3] * sy], [0, 0, 1]])

    def _img(self, m):
        cv2 = self.cv2
        try:
            img = self.to_bgr(m)
        except ValueError:
            return
        Km = self.Kmat(img)
        for tid, c in self.det.detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)):
            if tid != self.tag_id:
                continue
            h = self.tag_len / 2
            obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)
            ok, rv, tv = cv2.solvePnP(obj, c, Km, None, flags=getattr(cv2, "SOLVEPNP_IPPE_SQUARE", 0))
            if ok:
                with self.lock:
                    self.tags.append((time.monotonic(), cv2.Rodrigues(rv)[0], np.asarray(tv).ravel()))
                    self.tags = self.tags[-200:]
            break
        with self.lock:
            self.img, self.img_t = img, time.monotonic()

    def spin(self, secs):
        t0 = time.monotonic()
        while time.monotonic() - t0 < secs:
            self.rclpy.spin_once(self.node, timeout_sec=0.02)

    def tag(self, secs):
        """secs 동안 태그 -> (중심 tc, 회전 Rc, 개수) 카메라 좌표. 못 보면 None.
        Rc 열: 태그 x, y, 법선(카메라 쪽). 인쇄 태그는 OpenCV 에서 180° 돈 것으로 나온다:
        인쇄된 '위' 방향은 -Rc[:,1] (2026-12-13 확인)."""
        t0 = time.monotonic(); self.spin(secs)
        with self.lock:
            s = [x for x in self.tags if x[0] >= t0]
        if len(s) < 3:
            return None
        return np.median([x[2] for x in s], axis=0), s[len(s) // 2][1], len(s)

    def frame(self, after):
        """after(monotonic) 이후에 들어온 영상 하나."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < 3:
            self.spin(0.05)
            with self.lock:
                if self.img is not None and self.img_t > after:
                    return self.img.copy()
        return None

    # 서보
    def send(self, d, items):
        m = self.M["SP"](); m.duration = float(d)
        m.position = [self.M["P"](id=i, position=int(max(0, min(1000, round(p))))) for i, p in items]
        self.pub.publish(m)

    def read(self, sid):
        r = self.M["G"].Request(); r.cmd = [self.M["C"](id=sid, get_position=1, get_temperature=1)]
        f = self.cli.call_async(r); self.rclpy.spin_until_future_complete(self.node, f, timeout_sec=1.0); s = f.result()
        if s and s.success and s.state and len(s.state[0].position):
            return s.state[0].position[-1], (list(s.state[0].temperature) or [None])[-1]
        return None, None

    def hot(self, ids, limit=50):
        for i in ids:
            t = self.read(i)[1]
            if t is not None and t >= limit:
                return i, t
        return None

    def unload(self, sid):
        """토크 풀기. 이 보드는 enable_torque=1 이 '푸는' 명령 (weld_demo/FINDINGS.md)."""
        for _ in range(2):
            m = self.M["SS"](); m.state = [self.M["BS"](present_id=[1, sid], enable_torque=[1, 1])]
            self.st.publish(m); time.sleep(0.05)

    def dot(self, thr=50, save=None):
        """레이저를 잠깐 켜서 점을 찾는다 -> (u, v, 켠 영상) 또는 None.
        끈 영상과 켠 영상의 차이 (세 채널 중 가장 큰 값: 레이저 색과 상관없음. 지금 레이저는 초록)."""
        cv2 = self.cv2
        off = self.frame(time.monotonic())
        self.laser(True)
        on = self.frame(time.monotonic() + 0.2)
        self.laser(False)
        if off is None or on is None:
            return None
        mask = ((on.astype(int) - off.astype(int)).max(axis=2) > thr).astype(np.uint8)
        nlab, _, stats, cent = cv2.connectedComponentsWithStats(mask)
        if nlab < 2:
            return None
        j = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        if save:
            cv2.circle(on, (int(cent[j][0]), int(cent[j][1])), 10, (0, 255, 0), 2); cv2.imwrite(save, on)
        return float(cent[j][0]), float(cent[j][1]), on

    def on_plane(self, uv, img, tc, Rc):
        """픽셀 시선과 태그 평면의 교점 (카메라 좌표)."""
        ray = np.linalg.inv(self.Kmat(img)) @ np.array([uv[0], uv[1], 1.0])
        n = Rc[:, 2]
        return ray * (n @ tc) / (n @ ray)

    def seam_dv(self, uv, img, tc, Rc, seam_cm, off_up_cm=0.0):
        """화면에서 레이저 점이 용접선보다 몇 픽셀 아래인지 (+ = 점이 아래) 와 fy.
        용접선 = 태그 중심에서 인쇄된 아래쪽으로 seam_cm, 태그 가로 방향. 카메라 좌표에서 화면으로 투영."""
        Km = self.Kmat(img)
        S = tc + (-seam_cm + off_up_cm) / 100 * (-Rc[:, 1])
        p = [Km @ (S + t * Rc[:, 0]) for t in (-0.1, 0.1)]
        (u1, v1), (u2, v2) = [(q[0] / q[2], q[1] / q[2]) for q in p]
        v_line = v1 + (uv[0] - u1) * (v2 - v1) / (u2 - u1)
        return uv[1] - v_line, Km[1, 1]

    def laser(self, on):
        self.send(0.4, [(LASER_ID, LASER_ON if on else LASER_OFF)]); time.sleep(0.6)

    def close(self):
        try:
            self.rclpy.shutdown()
        except Exception:
            pass
