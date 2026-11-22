#!/usr/bin/env python3
# encoding: utf-8
"""Rule-based auto weld: the depth camera finds two yellow tapes on the grey board and the rod tip
runs a straight line from the left tape to the right one. Every run is saved as a dataset episode
(camera frames + servo state + commanded action) for training a policy later.

The depth camera sits on link4 of the arm (servo 22), so it moves with the arm. Detection always
happens from one saved "view pose"; the camera -> arm transform is calibrated for that pose only.

Usage (on the robot):
  python3 auto_weld.py calib-cam     # once: pick the view pose, then camera -> arm transform
  python3 auto_weld.py               # detect, weld, record; repeat after moving the robot or board
"""
import argparse
import datetime
import itertools
import json
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from sensor_msgs.msg import CameraInfo, Image

from rospider_arm import ARM, TOOL, Arm, fk, fmt, ik, plan_weld
from vision import draw, find_seam, find_tapes, fit_rigid, median_depth, seam_point, tape_point, view_image

HOME = os.path.expanduser('~/weld')
VIEW_TOPIC = '/weld/view'
VIEW_URL = 'http://192.168.55.1:8080/stream?topic=' + VIEW_TOPIC


def to_np(msg):
    """sensor_msgs/Image -> BGR uint8, or depth in metres (float32)."""
    h, w = msg.height, msg.width
    buf = np.frombuffer(msg.data, np.uint8).reshape(h, msg.step)
    if msg.encoding in ('rgb8', 'bgr8'):
        img = buf[:, :w * 3].reshape(h, w, 3)
        return np.ascontiguousarray(img[..., ::-1] if msg.encoding == 'rgb8' else img)
    if msg.encoding in ('16UC1', 'mono16'):
        return buf.view('<u2')[:, :w].astype(np.float32) / 1000.0
    if msg.encoding == '32FC1':
        return np.nan_to_num(buf.view('<f4')[:, :w].copy())
    raise ValueError(f'unsupported image encoding {msg.encoding}')


class Robot(Arm):
    def __init__(self, args):
        super().__init__('auto_weld')
        self.rgb = self.depth = self.K = None
        self.frame_id = 0               # bumps on every new colour frame
        self.create_subscription(Image, args.rgb_topic, self._on_rgb, 1)
        self.create_subscription(Image, args.depth_topic, self._on_depth, 1)
        self.create_subscription(CameraInfo, args.info_topic, self._on_info, 1)
        # live view for the browser (web_video_server): colour | depth, tapes and seam drawn on top
        self.status = ''
        self._view_pub = self.create_publisher(Image, VIEW_TOPIC, 1)
        self._seam, self._seam_t = None, 0.0
        self.create_timer(0.3, self._publish_view, callback_group=MutuallyExclusiveCallbackGroup())  # never delays servo replies

    def _publish_view(self):
        if self.rgb is None or self.depth is None:
            return
        try:
            rgb, depth = self.frames()
            tapes = find_tapes(rgb)[:7]
            if self.K is not None and time.monotonic() - self._seam_t > 2.0:     # rough seam, cheap: preview only
                self._seam = find_seam(depth, self.K, step=8, n_sample=1500, iters=40)
                self._seam_t = time.monotonic()
            v = view_image(rgb, depth, self.K, tapes, self._seam, self.status)
            msg = Image(height=v.shape[0], width=v.shape[1], encoding='bgr8', step=v.shape[1] * 3)
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.data = v.tobytes()
            self._view_pub.publish(msg)
        except Exception as e:      # a view glitch must never stop a run
            self.get_logger().warn(f'view: {e}', throttle_duration_sec=10)

    def _on_rgb(self, msg):
        self.rgb = to_np(msg)
        self.frame_id += 1

    def _on_depth(self, msg):
        self.depth = to_np(msg)

    def _on_info(self, msg):
        self.K = np.array(msg.k, float).reshape(3, 3)

    def frames(self):
        """Latest (bgr, depth in metres), depth resized onto the colour image if sizes differ
        (assumes the driver publishes depth registered to colour)."""
        rgb, depth = self.rgb, self.depth
        if depth.shape[:2] != rgb.shape[:2]:
            depth = cv2.resize(depth, (rgb.shape[1], rgb.shape[0]), interpolation=cv2.INTER_NEAREST)
        return rgb, depth

    def wait_camera(self, timeout=10):
        end = time.monotonic() + timeout
        while self.rgb is None or self.depth is None or self.K is None:
            if time.monotonic() > end:
                raise RuntimeError('카메라 영상이 안 들어옵니다. 카메라 노드와 --rgb-topic/--depth-topic/--info-topic 을 확인하세요.')
            time.sleep(0.05)

    def detect(self, n_frames=5, max_tapes=2, seam=False):
        """Yellow tapes, left to right in the image: ([(xyz or None, (u, v), mask)], rgb, depth, seam).
        Tapes are found in the last colour frame (the scene is still); depth is the per-pixel median
        of n_frames frames. With seam=True and two surfaces in view, each tape is moved onto the
        line where they meet (the weld seam) and `seam` describes it; otherwise seam is None and
        xyz comes from the plane under the tape. xyz is None for a tape with no usable depth."""
        frames = []
        for _ in range(n_frames):
            fid = self.frame_id
            while self.frame_id == fid:
                time.sleep(0.01)
            frames.append(self.frames())
        rgb = frames[-1][0]
        depth = median_depth([d for _, d in frames])
        tapes = sorted(find_tapes(rgb)[:max_tapes], key=lambda t: t[1][0])
        line = None
        if seam:
            near_tapes = np.zeros(depth.shape, bool)
            for m, _ in tapes:
                near_tapes |= cv2.dilate(m.astype(np.uint8), np.ones((15, 15), np.uint8)).astype(bool)
            line = find_seam(depth, self.K, exclude=near_tapes)
        out = []
        for m, uv in tapes:
            p = tape_point(depth, m, self.K)
            if line is not None:
                q = seam_point(uv, self.K, line)
                if q is not None and p is not None and np.linalg.norm(q - p) > 0.02:
                    print(f'  {where(uv, rgb.shape)} 테이프가 용접선에서 {np.linalg.norm(q - p) * 100:.1f} cm 떨어져 있습니다. '
                          '선 위의 가장 가까운 점을 씁니다.')
                p = q if q is not None else p
            out.append((p, uv, m))
        return out, rgb, depth, line


def where(uv, shape):
    """Rough place of a pixel in the image, for messages."""
    h, w = shape[:2]
    lr = '왼쪽' if uv[0] < w / 3 else '오른쪽' if uv[0] > 2 * w / 3 else '가운데'
    ud = '위' if uv[1] < h / 3 else '아래' if uv[1] > 2 * h / 3 else '가운데'
    return f'화면 {lr} {ud}'


def report_missing(tapes, rgb):
    """True if every tape has depth; otherwise says which ones to move."""
    bad = [uv for p, uv, _ in tapes if p is None]
    for uv in bad:
        print(f'  {where(uv, rgb.shape)} 테이프({int(uv[0])}, {int(uv[1])})는 깊이가 안 잡힙니다. 조금 옮겨 주세요.')
    return not bad


class Recorder:
    """Background logger: camera frames + measured servo pulses + last commanded pulses at `rate` Hz.
    episode/ rgb/NNNNNN.jpg, depth/NNNNNN.png (uint16 mm), steps.jsonl, meta.json"""

    def __init__(self, robot, out_dir, rate):
        self.robot, self.dir, self.period = robot, out_dir, 1.0 / rate
        self.phase = 'idle'
        os.makedirs(os.path.join(out_dir, 'rgb'))
        os.makedirs(os.path.join(out_dir, 'depth'))
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._t0 = time.monotonic()
        self.n = 0

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._thread.join()

    def _loop(self):
        with open(os.path.join(self.dir, 'steps.jsonl'), 'w') as f:
            nxt = time.monotonic()
            state = None
            while not self._stop.is_set():
                rgb, depth = self.robot.frames()
                try:
                    state = self.robot.read()
                except RuntimeError as e:      # keep recording: repeat the last reading, flag the step
                    print(f'  (기록) {e}')
                    if state is None:
                        nxt += self.period
                        time.sleep(max(0.0, nxt - time.monotonic()))
                        continue
                    state = dict(state, stale=True)
                name = '%06d' % self.n
                cv2.imwrite(os.path.join(self.dir, 'rgb', name + '.jpg'), rgb, [cv2.IMWRITE_JPEG_QUALITY, 90])
                cv2.imwrite(os.path.join(self.dir, 'depth', name + '.png'),
                            np.clip(depth * 1000, 0, 65535).astype(np.uint16))
                f.write(json.dumps({'t': round(time.monotonic() - self._t0, 3), 'frame': name, 'phase': self.phase,
                                    'state': [state[j] for j in ARM],
                                    'action': [self.robot.last_cmd.get(j) for j in ARM],
                                    **({'stale': True} if state.get('stale') else {})}) + '\n')
                self.n += 1
                nxt += self.period
                time.sleep(max(0.0, nxt - time.monotonic()))


def load_extrinsic(path):
    with open(path) as f:
        e = json.load(f)
    return np.array(e['R']), np.array(e['t']), {int(j): p for j, p in e['view_pose'].items()}


def pick_view_pose(robot):
    """Hand-guide the arm until the wrist camera looks down on the board; returns that pose."""
    print('팔 힘을 풉니다. 팔을 위로 들어 팔 끝 카메라가 판을 20~30cm 떨어져 비스듬히 내려다보게 잡아 두세요(용접할 때보다 높이).')
    input('팔을 잡고 Enter... ')
    robot.unload()
    while True:
        input('자세를 잡았으면(손은 그대로) Enter... ')
        rgb, depth = robot.frames()
        tapes = find_tapes(rgb)
        ok = [tape_point(depth, m, robot.K) is not None for m, _ in tapes]
        cv2.imwrite('/tmp/auto_weld_view.jpg', draw(rgb, tapes, ['%d' % i for i in range(len(tapes))]))
        print(f'  노란 테이프 {len(tapes)}개, 깊이 잡힌 것 {sum(ok)}개 (화면: /tmp/auto_weld_view.jpg)')
        if input('  이 자세로 정할까요? Enter=예, r=다시: ').strip().lower() != 'r':
            break
    view = robot.read()
    robot.hold()
    return view


def calib_cam(robot, args):
    """Camera sees 4-6 tapes, then the rod tip touches each one in any order -> camera->arm transform.
    Which touch belongs to which tape is found by trying every pairing and keeping the rigid fit
    with the smallest error."""
    robot.status = 'CALIB: set view pose'
    home = pick_view_pose(robot)
    robot.status = 'CALIB: tapes / touches'
    print('카메라 보정: A, B 테이프는 그대로 두고, 판 위에 노란 테이프를 2~4개 더 흩어 붙이세요.')
    print('(모두 4~6개, 한 줄로 늘어서지 않게, 서로 3cm 이상 떨어뜨려서)')
    while True:
        input('붙였으면 Enter... ')
        tapes, rgb, _, _ = robot.detect(max_tapes=7)
        if not 4 <= len(tapes) <= 6:
            print(f'  노란 테이프가 {len(tapes)}개 보입니다. 4~6개가 보여야 합니다.')
        elif report_missing(tapes, rgb):
            break
    cam_pts = [p for p, _, _ in tapes]
    print(f'  테이프 {len(cam_pts)}개 위치를 기억했습니다. 이제 테이프는 건드리지 마세요.')
    input('팔 힘을 풉니다. 팔을 잡고 Enter... ')
    robot.unload()
    arm_pts = []
    for k in range(len(cam_pts)):
        input(f'  [{k + 1}/{len(cam_pts)}] 아직 안 댄 테이프 하나의 한가운데에 용접봉 끝을 대고 Enter (순서 상관없음)... ')
        arm_pts.append(fk(robot.read(), args.tool)[0])
    robot.hold()
    robot.move_wait(home, 2.0)

    fits = sorted((fit_rigid([cam_pts[i] for i in perm], arm_pts)[2].max(), perm)
                  for perm in itertools.permutations(range(len(cam_pts))))
    (best, perm), (second, _) = fits[0], fits[1]
    cam_pts = [cam_pts[i] for i in perm]
    R, t, res = fit_rigid(cam_pts, arm_pts)
    if second < max(2 * best, 0.01):
        print(f'경고: 테이프 배치가 너무 대칭이라 짝을 확실히 못 정했습니다(다음 후보 오차 {second * 1000:.0f} mm). '
              '테이프를 불규칙하게 다시 붙이고 보정하세요.')
    with open(args.extrinsic, 'w') as f:
        json.dump({'R': R.tolist(), 't': t.tolist(), 'view_pose': home, 'residual_mm': (res * 1000).round(1).tolist(),
                   'cam_points': np.array(cam_pts).tolist(), 'arm_points': np.array(arm_pts).tolist(),
                   'tool': args.tool, 'date': datetime.datetime.now().isoformat(timespec='seconds')}, f, indent=1)
    print(f'저장: {args.extrinsic}  (평균 오차 {res.mean() * 1000:.1f} mm, 최대 {res.max() * 1000:.1f} mm)')
    if res.max() > 0.006:
        print('오차가 큽니다. 테이프 한가운데에 더 정확히 대고 다시 보정해 보세요.')
    print('보정용으로 더 붙인 테이프는 떼고 A, B 두 개만 남기세요.')


def bisector_tilt(w, mid):
    """Rod angle (deg from vertical) closest to direction w that the arm can take at `mid`: the rod
    always lies in the vertical plane through the yaw axis and the tip."""
    yaw = math.atan2(mid[1], mid[0])
    return math.degrees(math.atan2(w[0] * math.cos(yaw) + w[1] * math.sin(yaw), w[2]))


def clear_pose(xyz, tilt_deg, args, ref, up):
    """Pose with the tip moved `args.lift` off the work along `up`, to approach from / retreat to.
    Near the edge of reach the full lift may need another rod angle or less distance: tries
    args.lift, then 2/3 and 1/3 of it, each with the rod angle nearest the welding one."""
    for frac in (1, 2 / 3, 1 / 3):
        target = np.array(xyz) + up * args.lift * frac
        for d in sorted(range(-60, 61, 5), key=abs):
            p = ik(target, tilt_deg + d, args.tool, ref)
            if p is not None:
                return p
    return None


def episode(robot, args, R, t, home):
    tapes, rgb, depth, seam = robot.detect(max_tapes=3, seam=True)
    if len(tapes) != 2:
        print(f'노란 테이프가 {len(tapes)}개 보입니다. 정확히 두 개가 보여야 합니다.')
        return
    if not report_missing(tapes, rgb):
        return
    if seam is not None:        # fillet joint: hover and lift out of the corner, torch along its bisector
        n1, n2 = (R @ n for n in seam['normals'])
        out = (n1 + n2) / np.linalg.norm(n1 + n2)
        print(f'용접선 찾음: 두 면이 {180 - math.degrees(math.acos(np.clip(n1 @ n2, -1, 1))):.0f}도로 만나는 모서리')
    else:
        out = np.array([0.0, 0.0, 1.0])
        print('두 번째 면이 안 보여, 테이프 아래 평면 기준으로 갑니다.')
    a, b = (R @ tapes[i][0] + t + args.hover * out for i in range(2))   # left tape -> A, right tape -> B
    length = math.dist(a, b)
    print(f'A(왼쪽): {fmt(a)}\nB(오른쪽): {fmt(b)}\n직선 길이 {length * 100:.1f} cm')
    if length < 0.01:
        print('두 테이프가 너무 가깝습니다.')
        return
    prefer = args.tilt if args.tilt is not None else bisector_tilt(-out, (a + b) / 2) if seam else 160
    path, step, used = plan_weld(a, b, args.tool, args.seg, args.lead, home, prefer)
    if path is None:
        print('팔이 이 선에 닿지 않습니다. 로봇을 판에 더 가깝게 두세요.')
        return
    above_a = clear_pose(fk(path[0], args.tool)[0], used, args, path[0], out)
    above_b = clear_pose(b, used, args, path[-1], out)
    if above_a is None or above_b is None:
        print('테이프 위로 들어 올린 자세에 닿지 않습니다. 로봇을 판에 더 가깝게 두세요.')
        return
    dt = step / args.speed
    print(f'용접봉 각도 {used:.0f}도(목표 {prefer:.0f}도), {len(path)}개 점, 예상 {len(path) * dt:.1f}초')
    cv2.imwrite('/tmp/auto_weld_detect.jpg', draw(rgb, [(m, uv) for _, uv, m in tapes], ['A', 'B']))
    if input('Enter=실행, s=건너뛰기 (탐지 화면: /tmp/auto_weld_detect.jpg): ').strip().lower() == 's':
        return

    ep_dir = os.path.join(args.out, datetime.datetime.now().strftime('ep_%Y%m%d_%H%M%S'))
    meta = {'tool': args.tool, 'speed': args.speed, 'tilt': used, 'hover': args.hover, 'lift': args.lift,
            'joints': ARM, 'K': robot.K.tolist(), 'R': R.tolist(), 't': t.tolist(), 'home': [home[j] for j in ARM],
            'tapes_px': [list(uv) for _, uv, _ in tapes], 'tapes_cam': [p.tolist() for p, _, _ in tapes],
            'A': a.tolist(), 'B': b.tolist(), 'path': [[p[j] for j in ARM] for p in path],
            'seam_cam': None if seam is None else {k: np.asarray(v).tolist() for k, v in seam.items()},
            'away_from_work': out.tolist()}
    with Recorder(robot, ep_dir, args.rate) as rec:
        cv2.imwrite(os.path.join(ep_dir, 'detect.jpg'), draw(rgb, [(m, uv) for _, uv, m in tapes], ['A', 'B']))
        rec.phase = robot.status = 'approach'
        robot.move_wait(above_a, 2.0)
        rec.phase = robot.status = 'weld'
        robot.run_path(path, dt)
        rec.phase = robot.status = 'retract'
        robot.move_wait(above_b, 1.0)
        robot.move_wait(home, 2.0)
    robot.status = 'done'
    meta['steps'] = rec.n
    meta['success'] = input('선이 테이프 위를 잘 지나갔나요? y/n: ').strip().lower() == 'y'
    with open(os.path.join(ep_dir, 'meta.json'), 'w') as f:
        json.dump(meta, f, indent=1)
    print(f'저장: {ep_dir} ({rec.n}프레임)')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', nargs='?', default='run', choices=['run', 'calib-cam'])
    ap.add_argument('--tool', type=float, default=TOOL, help='joint4 axis -> rod tip (m)')
    ap.add_argument('--speed', type=float, default=0.01, help='tip speed along the line (m/s)')
    ap.add_argument('--seg', type=float, default=0.008, help='waypoint spacing (m)')
    ap.add_argument('--lead', type=float, default=0.01, help='run-up before A (m), takes up backlash')
    ap.add_argument('--tilt', type=float, default=None,
                    help='preferred torch angle from vertical (deg, 180 = straight down); default: into the '
                         'corner along its bisector if a seam is found, else 160')
    ap.add_argument('--hover', type=float, default=0.003, help='tip gap from the work while welding (m)')
    ap.add_argument('--lift', type=float, default=0.03, help='height to approach from and retreat to (m)')
    ap.add_argument('--rate', type=float, default=10, help='dataset recording rate (Hz)')
    ap.add_argument('--out', default=os.path.join(HOME, 'dataset'))
    ap.add_argument('--extrinsic', default=os.path.join(HOME, 'cam_extrinsic.json'))
    ap.add_argument('--rgb-topic', default='/depth_cam/rgb/image_raw')
    ap.add_argument('--depth-topic', default='/depth_cam/depth/image_raw')
    ap.add_argument('--info-topic', default='/depth_cam/rgb/camera_info')
    args = ap.parse_args()

    rclpy.init()
    robot = Robot(args)
    try:
        robot.wait_camera()
        print(f'실시간 카메라 화면(컬러 | 깊이): {VIEW_URL}')
        if args.mode == 'calib-cam':
            calib_cam(robot, args)
            return
        if not os.path.exists(args.extrinsic):
            print(f'{args.extrinsic} 가 없습니다. 먼저 python3 auto_weld.py calib-cam 을 하세요.')
            return
        R, t, home = load_extrinsic(args.extrinsic)
        robot.move_wait(home, 2.0)      # the transform only holds from the calibrated view pose
        while input('\nEnter=탐지, q=종료: ').strip().lower() != 'q':
            episode(robot, args, R, t, home)
    except KeyboardInterrupt:
        pass
    finally:
        robot.close()


if __name__ == '__main__':
    main()
