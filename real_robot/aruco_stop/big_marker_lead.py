#!/usr/bin/env python3
"""big_marker_lead.py - 코스 앞부분: 큰 태그(ID 2)를 따라가다가 작은 태그(ID 1)가 보이면 넘겨준다.

흐름
  1. 큰 태그(ID 2, 우드락판)를 보고 방향을 맞추며 일정한 속도로 걷는다 (평지 + 계단).
  2. 계단에서 몸이 흔들려 큰 태그를 잠깐 놓쳐도 --lost_hold_s 초 동안은 똑바로 계속 간다.
  3. 작은 태그(ID 1, 용접판)가 --handoff_frames 프레임 연속으로 잡히면 잠깐 서고 끝낸다 (종료 코드 0).
     → course_run.sh 가 이어서 aruco_stop_v2.py 를 실행해서 판 앞에 정확히 선다.
  실패(큰 태그를 오래 놓침, 너무 가까운데 작은 태그 없음, 시간 초과, Ctrl+C)면 멈추고 종료 코드 1.

큰 태그는 "방향"만 잡는 데 쓴다. 그래서 크기(--big_len)가 조금 틀려도 걷는 데는 문제가 없다.
크기는 화면에 표시하는 거리와 안전 거리(--big_min_m) 계산에만 쓰인다.

모드
  --mode watch : 안 움직임. 태그 인식, 픽셀 크기, 거리만 본다. 마커 크기 고를 때 쓴다.
  --mode run   : 걷는다. 강화학습 보행(deploy_stop.py)에 /aruco_stop/cmd 로 명령을 보낸다.

카메라 화면: 노트북 브라우저에서 http://192.168.149.1:8090 (USB 연결이면 192.168.55.1:8090)

[12/3 수정]
  * 정지 판단: 작은 태그 거리 한 프레임이 아니라 최근 --stop_frames 프레임 중앙값으로 판단 (흔들림에 일찍 서는 것 방지)
  * 작은 태그 단계 시간 제한 --small_timeout_s (0.06 에서 제자리걸음만 하는 경우 대비)
  * 작은 태그를 놓쳤을 때 마지막 거리가 stop_m + --near_lost_m 안이면 1초 더 가지 않고 그 자리에서 정지 (DONE)
  * 정지 뒤 SETTLE: 0 을 계속 보내면서 정지 후 --settle_skip_s ~ +--settle_s 구간의 거리를 재서 '최종 거리' 로 기록
    (deploy_stop 은 정지 1.5초 뒤 기본자세로 바꾸므로 그 전에 잰다). 그 구간 가운데에서 사진 1장 저장
  * 기록: logs/lead_<시각>.csv (프레임마다), logs/summary.csv (실행마다 한 줄 추가)
"""
import argparse
import csv
import math
import os
import statistics
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

# 실기 캘리브레이션 (src/peripherals/config/camera_info.yaml, 640x480). camera_info 토픽이 오면 그걸 쓴다.
DEF_K = (521.889, 525.090, 339.687, 240.343, 640, 480)


# ---------------------------------------------------------------- 태그 인식
class TagDetector:
    def __init__(self):
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        if hasattr(cv2.aruco, "ArucoDetector"):
            p = cv2.aruco.DetectorParameters()
        else:
            p = cv2.aruco.DetectorParameters_create()
        # 멀리 있는 작은 태그도 찾도록
        if hasattr(p, "aprilTagQuadDecimate"):
            p.aprilTagQuadDecimate = 1.0
        p.minMarkerPerimeterRate = 0.01
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.dict, self.params = d, p
        self.det = cv2.aruco.ArucoDetector(d, p) if hasattr(cv2.aruco, "ArucoDetector") else None

    def detect(self, gray):
        if self.det is not None:
            corners, ids, _ = self.det.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dict, parameters=self.params)
        out = []
        if ids is not None:
            for c, i in zip(corners, ids.ravel()):
                out.append((int(i), c.reshape(4, 2).astype(np.float64)))
        return out


def tag_geometry(corners, L, K):
    """태그 중심 x[px], 한 변 픽셀, 카메라 앞 거리 z[m] (PnP)."""
    fx, fy, cx, cy = K
    side = float(np.mean([np.linalg.norm(corners[i] - corners[(i + 1) % 4]) for i in range(4)]))
    u = float(corners[:, 0].mean())
    h = L / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)
    Km = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], np.float64)
    z = fx * L / max(side, 1e-6)
    try:
        flag = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)
        ok, _, tv = cv2.solvePnP(obj, corners, Km, None, flags=flag)
        zz = float(np.asarray(tv).ravel()[2]) if ok else -1.0
        if zz > 0:
            z = zz
    except cv2.error:
        pass
    return u, side, z


# ---------------------------------------------------------------- 판단 (ROS 없이 테스트 가능)
class Lead:
    """매 프레임 태그 정보 -> (vx, wz, 상태, 메시지)."""

    def __init__(self, a):
        self.a = a
        self.state = "WAIT"          # WAIT -> GO <-> HOLD -> PAUSE -> HANDOFF / FAIL
        self.t0 = None
        self.last_big_t = None
        self.small_cnt = 0
        self.wz = 0.0
        self.big_z = None
        self.paused_done = False
        self.pause_until = None
        self.msg = ""
        self.last_small_t = None
        self.small_z = None
        self.small_t0 = None          # 작은 태그 단계 시작 시각
        self.zbuf = []                # 최근 작은 태그 거리 (중앙값용)
        self.stop_z = None            # 정지 판단에 쓴 거리
        self.stop_t = None            # 정지 명령 시각
        self.result = ""              # DONE 이유 (도착 / 근처에서 놓침)

    def step(self, t, big, small, fx):
        """big/small: None 또는 (u_px, side_px, z_m). fx: 초점거리(px), cx는 self.cx."""
        a = self.a
        if self.t0 is None:
            self.t0 = t
        el = t - self.t0
        if self.state in ("HANDOFF", "FAIL", "DONE"):
            return 0.0, 0.0
        if self.state == "SMALL":
            return self._small(t, small, fx)
        if el > a.max_run_s:
            return self._fail("시간 초과 (--max_run_s)")

        # 작은 태그: 연속으로 잡히면 넘겨주기
        near = small is not None and small[2] <= a.handoff_max_m
        self.small_cnt = self.small_cnt + 1 if near else 0
        if self.small_cnt >= a.handoff_frames and el >= a.start_delay:
            if a.stop_m is None:                      # 예전 방식: 여기서 끝내고 v2 로 넘김
                self.state = "HANDOFF"
                self.msg = f"작은 태그(ID {a.small_id}) {self.small_cnt}프레임 연속 -> 넘겨주기 (작은 태그 {small[2]:.2f} m)"
                return 0.0, 0.0
            self.state = "SMALL"                      # 같은 프로그램에서 이어서 (명령이 끊기지 않음)
            self.small_t0 = t
            print(f"[전환] 작은 태그(ID {a.small_id}) {small[2]:.2f} m -> 작은 태그 보고 판 앞까지 (정지 {a.stop_m:.2f} m)", flush=True)
            return self._small(t, small, fx)

        if el < a.start_delay:
            self.state = "WAIT"
            if big is not None:
                self.last_big_t = t
            self.msg = f"출발 대기 {a.start_delay - el:.1f}s"
            return 0.0, 0.0

        # 중간 멈춤 (선택: --pause_at_m)
        if self.pause_until is not None:
            if t < self.pause_until:
                self.state = "PAUSE"
                self.msg = f"멈춤 {self.pause_until - t:.1f}s (작은 태그 찾는 중)"
                return 0.0, 0.0
            self.pause_until = None
            self.paused_done = True

        if big is not None:
            u, side, z = big
            self.last_big_t = t
            self.big_z = z
            if getattr(a, "big_stop_m", None) is not None and z <= a.big_stop_m:
                self.state = "DONE"
                self.msg = f"큰 태그 {z:.3f} m <= 정지 {a.big_stop_m:.2f} m -> 정지 명령"
                return 0.0, 0.0
            if z < a.big_min_m:
                return self._fail(f"큰 태그가 {z:.2f} m로 너무 가까운데 작은 태그가 안 보임 (--big_min_m {a.big_min_m})")
            if a.pause_at_m and not self.paused_done and z <= a.pause_at_m:
                self.pause_until = t + a.pause_s
                self.state = "PAUSE"
                self.msg = f"큰 태그 {z:.2f} m -> {a.pause_s:.0f}초 멈춤"
                return 0.0, 0.0
            bearing = math.atan2(u - self.cx, fx)          # +: 태그가 오른쪽
            target = max(-a.wz_max, min(a.wz_max, -a.k_turn * bearing))
            self.wz = a.wz_smooth * self.wz + (1 - a.wz_smooth) * target
            self.state = "GO"
            self.msg = f"큰 태그 {z:.2f} m  방향 {math.degrees(bearing):+.1f}°  ({side:.0f}px)"
            return a.speed, self.wz

        # 큰 태그 안 보임
        if self.last_big_t is None:
            if el > a.start_delay + a.search_s:
                return self._fail("큰 태그(ID %d)를 한 번도 못 봄" % a.big_id)
            self.state = "WAIT"
            self.msg = "큰 태그 찾는 중 (안 움직임)"
            return 0.0, 0.0
        lost = t - self.last_big_t
        if lost <= a.lost_hold_s:
            self.wz *= 0.8                       # 방향은 서서히 똑바로
            self.state = "HOLD"
            self.msg = f"큰 태그 놓침 {lost:.1f}s -> 똑바로 계속 (최대 {a.lost_hold_s:.0f}s)"
            return a.speed, self.wz
        return self._fail(f"큰 태그를 {lost:.1f}초 놓침")

    def _small(self, t, small, fx):
        """2단계: 작은 태그로 방향을 맞추며 다가가 --stop_m 에서 정지 명령."""
        a = self.a
        if self.small_t0 is not None and t - self.small_t0 > a.small_timeout_s:
            return self._fail(f"작은 태그 단계 시간 초과 {a.small_timeout_s:.0f}s (마지막 {self.small_z:.3f} m)")
        if small is not None:
            u, side, z = small
            self.last_small_t, self.small_z = t, z
            self.zbuf = (self.zbuf + [z])[-a.stop_frames:]
            zm = statistics.median(self.zbuf)
            if len(self.zbuf) >= a.stop_frames and zm <= a.stop_m:
                return self._done(t, zm, "도착")
            bearing = math.atan2(u - self.cx, fx)
            target = max(-a.wz_max, min(a.wz_max, -a.k_turn * bearing))
            self.wz = a.wz_smooth * self.wz + (1 - a.wz_smooth) * target
            # slow_m 부터 min_vx 까지 줄임
            if zm >= a.slow_m:
                vx = a.speed
            else:
                f = (zm - a.stop_m) / max(a.slow_m - a.stop_m, 1e-3)
                vx = a.min_vx + (a.speed - a.min_vx) * max(0.0, min(1.0, f))
            self.msg = f"작은 태그 {z:.3f} m (중앙값 {zm:.3f})  방향 {math.degrees(bearing):+.1f}°  ({side:.0f}px)  정지 {a.stop_m:.2f}"
            return vx, self.wz
        lost = t - (self.last_small_t or t)
        if self.small_z is not None and self.small_z <= a.stop_m + a.near_lost_m:
            return self._done(t, self.small_z, "정지 거리 근처에서 태그 놓침")
        if lost <= a.small_lost_s:
            self.wz *= 0.8
            self.msg = f"작은 태그 놓침 {lost:.1f}s -> 천천히 똑바로"
            return a.min_vx, self.wz
        return self._fail(f"작은 태그를 {lost:.1f}초 놓침 (마지막 {self.small_z:.2f} m)")

    def _done(self, t, z, why):
        self.state = "DONE"
        self.stop_z, self.stop_t, self.result = z, t, why
        self.msg = f"{why}: 작은 태그 {z:.3f} m (정지 {self.a.stop_m:.2f} m) -> 정지 명령"
        return 0.0, 0.0

    def _fail(self, why):
        self.state = "FAIL"
        self.msg = why
        return 0.0, 0.0


# ---------------------------------------------------------------- 카메라 화면 (브라우저)
class Viewer:
    def __init__(self, port):
        self.jpg = None
        self.lock = threading.Lock()
        viewer = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path != "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.end_headers()
                    self.wfile.write(b"<html><body style='margin:0;background:#111'>"
                                     b"<img src='/stream' style='width:100%'></body></html>")
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                self.end_headers()
                try:
                    while True:
                        with viewer.lock:
                            j = viewer.jpg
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
            self.ok = True
        except OSError as e:
            print(f"[화면] 포트 {port} 사용 불가 ({e}) - 화면 없이 계속")
            self.srv, self.ok = None, False

    def put(self, img):
        ok, j = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self.lock:
                self.jpg = j.tobytes()

    def close(self):
        if self.srv:
            self.srv.shutdown()
            self.srv.server_close()


COL = {"WAIT": (200, 200, 200), "GO": (0, 200, 0), "HOLD": (0, 170, 255), "PAUSE": (255, 200, 0),
       "HANDOFF": (255, 0, 255), "FAIL": (0, 0, 255), "WATCH": (200, 200, 200),
       "SMALL": (255, 0, 255), "DONE": (0, 255, 255), "SETTLE": (0, 255, 255)}


def draw(img, tags, a, state, msg, vx, wz):
    for tid, c in tags:
        col = (0, 255, 0) if tid == a.big_id else (255, 0, 255) if tid == a.small_id else (128, 128, 128)
        cv2.polylines(img, [c.astype(np.int32)], True, col, 2)
        cv2.putText(img, f"ID{tid}", tuple(c[0].astype(int)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    cv2.rectangle(img, (0, 0), (img.shape[1], 28), (0, 0, 0), -1)
    cv2.putText(img, f"{state}  vx {vx:+.2f} wz {wz:+.2f}", (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                COL.get(state, (255, 255, 255)), 2)
    # 한글은 화면에 못 쓰므로 터미널 로그를 본다
    return img


# ---------------------------------------------------------------- 이미지 변환 (cv_bridge 없이)
def to_bgr(m):
    enc = m.encoding.lower()
    buf = np.frombuffer(m.data, np.uint8)
    if enc in ("rgb8", "bgr8"):
        img = buf.reshape(m.height, m.step)[:, : m.width * 3].reshape(m.height, m.width, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == "rgb8" else img.copy()
    if enc in ("rgba8", "bgra8"):
        img = buf.reshape(m.height, m.step)[:, : m.width * 4].reshape(m.height, m.width, 4)
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR if enc == "rgba8" else cv2.COLOR_BGRA2BGR)
    if enc in ("mono8", "8uc1"):
        img = buf.reshape(m.height, m.step)[:, : m.width]
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if enc in ("yuv422", "yuv422_yuy2", "yuyv"):
        img = buf.reshape(m.height, m.step)[:, : m.width * 2].reshape(m.height, m.width, 2)
        return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_YUYV)
    raise ValueError(f"모르는 영상 형식: {m.encoding}")


# ---------------------------------------------------------------- 기록
def write_logs(log_dir, stamp, rows, lead, settle, a, code):
    try:
        p = os.path.join(log_dir, f"lead_{stamp}.csv")
        with open(p, "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["t", "state", "big_z", "big_u", "small_z", "small_u", "vx", "wz", "msg"])
            wr.writerows(rows)
        fz = statistics.median(settle["z"]) if settle["z"] else None
        fb = statistics.median(settle["bear"]) if settle["bear"] else None
        sp = os.path.join(log_dir, "summary.csv")
        new = not os.path.exists(sp)
        with open(sp, "a", newline="") as f:
            wr = csv.writer(f)
            if new:
                wr.writerow(["stamp", "state", "result", "stop_m", "stop_z", "final_z", "overshoot_cm",
                             "final_bearing_deg", "settle_n", "speed", "min_vx", "msg", "image"])
            wr.writerow([stamp, lead.state, lead.result, a.stop_m,
                         f"{lead.stop_z:.4f}" if lead.stop_z is not None else "",
                         f"{fz:.4f}" if fz is not None else "",
                         f"{(lead.stop_z - fz) * 100:.1f}" if (fz is not None and lead.stop_z is not None) else "",
                         f"{fb:.1f}" if fb is not None else "", len(settle["z"]),
                         a.speed, a.min_vx, lead.msg, settle["img_saved"] or ""])
        print(f"[기록] {p}, {sp}")
    except Exception as e:          # 기록 실패가 정지를 막으면 안 됨
        print(f"[기록 실패] {e}")


# ---------------------------------------------------------------- ROS
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=["watch", "run"], default="watch")
    ap.add_argument("--big_id", type=int, default=2)
    ap.add_argument("--big_len", type=float, default=0.10, help="큰 태그 검은 사각형 한 변 [m]")
    ap.add_argument("--small_id", type=int, default=1)
    ap.add_argument("--small_len", type=float, default=0.035, help="작은 태그 검은 사각형 한 변 [m]")
    ap.add_argument("--speed", type=float, default=0.15, help="걷는 속도 vx [m/s]")
    ap.add_argument("--k_turn", type=float, default=1.2, help="방향 맞추는 세기")
    ap.add_argument("--wz_max", type=float, default=0.4)
    ap.add_argument("--wz_smooth", type=float, default=0.7, help="0~1, 클수록 방향을 천천히 바꿈")
    ap.add_argument("--lost_hold_s", type=float, default=3.0, help="큰 태그를 놓쳐도 똑바로 계속 갈 시간")
    ap.add_argument("--handoff_frames", type=int, default=5, help="작은 태그가 몇 프레임 연속이면 넘길지")
    ap.add_argument("--handoff_max_m", type=float, default=0.65,
                    help="작은 태그가 이 거리 안에 들어와야 넘겨줌 (v2가 확실히 보는 거리)")
    ap.add_argument("--stop_m", type=float, default=None,
                    help="작은 태그 거리가 이 값이 되면 정지 명령 (주면 2단계까지 이 프로그램이 함)")
    ap.add_argument("--slow_m", type=float, default=0.50, help="작은 태그가 이 거리부터 속도를 줄임")
    ap.add_argument("--min_vx", type=float, default=0.06, help="줄인 최저 속도")
    ap.add_argument("--small_lost_s", type=float, default=1.0, help="2단계에서 작은 태그를 놓쳐도 계속 갈 시간")
    ap.add_argument("--stop_frames", type=int, default=3, help="정지 판단에 쓰는 최근 프레임 수 (중앙값)")
    ap.add_argument("--small_timeout_s", type=float, default=20.0, help="작은 태그 단계 최대 시간 [s]")
    ap.add_argument("--near_lost_m", type=float, default=0.03,
                    help="작은 태그를 놓쳤을 때 마지막 거리가 stop_m + 이 값 안이면 그 자리에서 정지")
    ap.add_argument("--settle_skip_s", type=float, default=0.8, help="정지 후 이 시간 동안은 거리 안 씀 (걸음 마무리)")
    ap.add_argument("--settle_s", type=float, default=0.6,
                    help="그 뒤 이 시간 동안 잰 거리의 중앙값 = 최종 거리. deploy_stop --stop_hold(1.5s) 안에 끝나야 함")
    ap.add_argument("--log_dir", default=None, help="기록 폴더. 비우면 이 파일 옆 logs/")
    ap.add_argument("--big_stop_m", type=float, default=None,
                    help="큰 태그 거리가 이 값이 되면 정지 (작은 태그 안 씀)")
    ap.add_argument("--big_min_m", type=float, default=0.40, help="큰 태그가 이보다 가까운데 작은 태그가 없으면 멈춤")
    ap.add_argument("--pause_at_m", type=float, default=None, help="(선택) 큰 태그가 이 거리가 되면 한 번 멈춤")
    ap.add_argument("--pause_s", type=float, default=2.0)
    ap.add_argument("--start_delay", type=float, default=2.0)
    ap.add_argument("--search_s", type=float, default=5.0, help="출발 후 큰 태그를 이 시간 안에 못 찾으면 끝")
    ap.add_argument("--max_run_s", type=float, default=90.0)
    ap.add_argument("--out_topic", default="/aruco_stop/cmd",
                    help="강화학습 보행이면 /aruco_stop/cmd, Hiwonder 기본 걸음이면 /controller/cmd_vel")
    ap.add_argument("--color_topic", default=None, help="비우면 자동으로 찾음")
    ap.add_argument("--view_port", type=int, default=8090)
    ap.add_argument("--no_view", action="store_true")
    a = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import Image, CameraInfo
    from geometry_msgs.msg import Twist, TwistStamped

    rclpy.init()
    node = Node("big_marker_lead")

    # 컬러 토픽 찾기
    topic = a.color_topic
    if topic is None:
        t_end = time.time() + 5
        while topic is None and time.time() < t_end:
            imgs = [n for n, ts in node.get_topic_names_and_types() if "sensor_msgs/msg/Image" in ts]
            for pref in ("/depth_cam/rgb/image_raw", "/depth_cam/color/image_raw"):
                if pref in imgs:
                    topic = pref
            if topic is None:
                cand = [n for n in imgs if ("rgb" in n or "color" in n) and "depth/" not in n]
                topic = cand[0] if cand else None
            if topic is None:
                rclpy.spin_once(node, timeout_sec=0.2)
        if topic is None:
            sys.exit("컬러 카메라 토픽을 못 찾음. 카메라를 켰는지 확인 (ros2 launch peripherals depth_camera.launch.py)\n"
                     "직접 지정: --color_topic /토픽/이름")
    info_topic = topic.rsplit("/", 1)[0] + "/camera_info"
    print(f"[카메라] {topic}")

    # 출력 (run 모드)
    pub, msg_cls = None, Twist
    if a.mode == "run":
        types = dict(node.get_topic_names_and_types())
        tl = types.get(a.out_topic, [])
        if "geometry_msgs/msg/TwistStamped" in tl:
            msg_cls = TwistStamped
        elif tl and "geometry_msgs/msg/Twist" not in tl:
            sys.exit(f"{a.out_topic} 형식이 {tl} 라서 보낼 수 없음. 이 줄을 캡처해서 보내 주세요.")
        if not tl:
            print(f"[주의] {a.out_topic} 를 받는 프로그램이 아직 없음. 보행 코드(deploy_stop.py)가 켜져 있는지 확인. Twist 로 보냄.")
        pub = node.create_publisher(msg_cls, a.out_topic, 10)
        print(f"[출력] {a.out_topic} ({msg_cls.__name__})")

    def send(vx, wz):
        if pub is None:
            return
        m = msg_cls()
        tw = m.twist if msg_cls is TwistStamped else m
        if msg_cls is TwistStamped:
            m.header.stamp = node.get_clock().now().to_msg()
        tw.linear.x, tw.angular.z = float(vx), float(wz)
        pub.publish(m)

    K = list(DEF_K)
    lead = Lead(a)
    det = TagDetector()
    viewer = None if a.no_view else Viewer(a.view_port)
    if viewer and viewer.ok:
        print(f"[화면] 노트북 브라우저에서 http://192.168.149.1:{a.view_port}")
    st = {"cmd": (0.0, 0.0), "last_img": None, "last_print": 0.0, "done": False}

    def cb_info(m):
        if m.k[0] > 0:
            K[:] = [m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height]

    # ---- 기록
    log_dir = a.log_dir or os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
    os.makedirs(log_dir, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    rows = []          # 프레임마다 (끝날 때 한 번에 씀)
    settle = {"z": [], "bear": [], "img_saved": None}

    def cb_img(m):
        if st["done"]:
            return
        try:
            img = to_bgr(m)
        except ValueError as e:
            print(e)
            return
        now = time.monotonic()
        st["last_img"] = now
        h, w = img.shape[:2]
        sx, sy = w / K[4], h / K[5]
        Kc = (K[0] * sx, K[1] * sy, K[2] * sx, K[3] * sy)
        tags = det.detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        big = small = None
        for tid, c in tags:
            if tid == a.big_id and big is None:
                big = tag_geometry(c, a.big_len, Kc)
            elif tid == a.small_id and small is None:
                small = tag_geometry(c, a.small_len, Kc)
        lead.cx = Kc[2]
        finish = False
        if a.mode == "watch":
            vx = wz = 0.0
            state = "WATCH"
            parts = []
            for name, tid, g in (("큰", a.big_id, big), ("작은", a.small_id, small)):
                parts.append(f"{name} ID{tid}: " + (f"{g[2]:.2f} m, {g[1]:.0f}px" if g else "없음"))
            msg = "  |  ".join(parts)
        elif lead.state == "DONE" and lead.stop_t is not None:
            # 정지 후: 0 을 계속 보내면서 정해진 구간의 거리를 잰다
            vx = wz = 0.0
            send(0.0, 0.0)
            dt = now - lead.stop_t
            state = "SETTLE"
            if a.settle_skip_s <= dt <= a.settle_skip_s + a.settle_s:
                if small is not None:
                    settle["z"].append(small[2])
                    settle["bear"].append(math.degrees(math.atan2(small[0] - Kc[2], Kc[0])))
                if settle["img_saved"] is None and dt >= a.settle_skip_s + a.settle_s / 2:
                    p = os.path.join(log_dir, f"stop_{stamp}.jpg")
                    cv2.imwrite(p, draw(img.copy(), tags, a, "SETTLE", "", 0.0, 0.0))
                    settle["img_saved"] = p
            msg = f"정지 후 {dt:.1f}s 거리 재는 중 ({len(settle['z'])}개)"
            if dt > a.settle_skip_s + a.settle_s:
                finish = True
        else:
            vx, wz = lead.step(now, big, small, Kc[0])
            state, msg = lead.state, lead.msg
            st["cmd"] = (vx, wz)
            send(vx, wz)
        rows.append([f"{now:.3f}", state,
                     f"{big[2]:.4f}" if big else "", f"{big[0]:.1f}" if big else "",
                     f"{small[2]:.4f}" if small else "", f"{small[0]:.1f}" if small else "",
                     f"{vx:.3f}", f"{wz:.3f}", msg])
        if now - st["last_print"] > 0.4 or state in ("HANDOFF", "FAIL", "DONE") or finish:
            st["last_print"] = now
            print(f"[{state:7s}] {msg}   vx {vx:+.2f} wz {wz:+.2f}", flush=True)
        if viewer and viewer.ok:
            viewer.put(draw(img, tags, a, state, msg, vx, wz))
        if state in ("HANDOFF", "FAIL") or finish:
            st["done"] = True

    for rel in (ReliabilityPolicy.BEST_EFFORT, ReliabilityPolicy.RELIABLE):
        q = QoSProfile(reliability=rel, history=HistoryPolicy.KEEP_LAST, depth=2)
        node.create_subscription(Image, topic, cb_img, q)
        node.create_subscription(CameraInfo, info_topic, cb_info, q)

    code = 1
    try:
        t_start = time.monotonic()
        while rclpy.ok() and not st["done"]:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            li = st["last_img"]
            if (li is None and now - t_start > 5) or (li is not None and now - li > 1.0):
                print("[멈춤] 카메라 영상이 안 들어옴")
                break
        code = 0 if lead.state in ("HANDOFF", "DONE") else 1
        if a.mode == "watch":
            code = 0
    except KeyboardInterrupt:
        print("\n[Ctrl+C] 정지")
        code = 130
    finally:
        # 서기: 짧게 0 을 보낸다 (HANDOFF 뒤에는 aruco_stop_v2.py 가 이어받는다)
        for _ in range(5):
            send(0.0, 0.0)
            time.sleep(0.05)
        if a.mode == "run":
            write_logs(log_dir, stamp, rows, lead, settle, a, code)
        if viewer:
            viewer.close()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    if lead.state == "HANDOFF":
        print("[넘겨주기] 작은 태그 단계로")
    if lead.state == "DONE":
        print(f"[도착] {lead.msg}")
        if settle["z"]:
            fz = statistics.median(settle["z"])
            print(f"[최종] 정지 명령 {lead.stop_z:.3f} m -> 최종 {fz:.3f} m (더 간 거리 {(lead.stop_z - fz) * 100:+.1f} cm)"
                  f"  방향 {statistics.median(settle['bear']):+.1f}°")
        else:
            print("[최종] 정지 후 작은 태그가 안 보여서 최종 거리 없음")
    sys.exit(code)


if __name__ == "__main__":
    main()
