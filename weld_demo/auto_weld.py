#!/usr/bin/env python3
# encoding: utf-8
"""Rule-based auto weld: the depth camera finds two yellow tapes on the grey board and the rod tip
runs a straight line from the left tape to the right one. Every run is saved as a dataset episode
(camera frames + servo state + commanded action) for training a policy later.

Usage (on the robot):
  python3 auto_weld.py calib-cam     # once, after mounting/moving the camera: camera -> arm transform
  python3 auto_weld.py               # detect, weld, record; repeat after moving the robot or board
"""
import argparse
import datetime
import json
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import CameraInfo, Image

from rospider_arm import ARM, TOOL, Arm, fk, fmt, ik, plan_weld
from vision import draw, find_tapes, fit_rigid, tape_point

HOME = os.path.expanduser('~/weld')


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

    def detect(self, n_frames=5):
        """Yellow tapes in camera frame, left to right in the image: [(xyz, (u, v), mask)], plus the
        last colour/depth frames. Each point is the median over n_frames frames to cut depth noise."""
        per_frame, last = [], None
        for _ in range(n_frames):
            fid = self.frame_id
            while self.frame_id == fid:
                time.sleep(0.01)
            rgb, depth = self.frames()
            tapes = sorted(find_tapes(rgb)[:2], key=lambda t: t[1][0])
            pts = [tape_point(depth, m, self.K) for m, _ in tapes]
            if pts and all(p is not None for p in pts):
                per_frame.append(pts)
            last = (rgb, depth, tapes)
        rgb, depth, tapes = last
        counts = {len(p) for p in per_frame}
        if not per_frame or counts != {len(tapes)}:     # the count flickered between frames
            return [], rgb, depth
        pts = np.median(np.array(per_frame), axis=0)
        return [(pts[i], tapes[i][1], tapes[i][0]) for i in range(len(pts))], rgb, depth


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
            while not self._stop.is_set():
                rgb, depth = self.robot.frames()
                state = self.robot.read()
                name = '%06d' % self.n
                cv2.imwrite(os.path.join(self.dir, 'rgb', name + '.jpg'), rgb, [cv2.IMWRITE_JPEG_QUALITY, 90])
                cv2.imwrite(os.path.join(self.dir, 'depth', name + '.png'),
                            np.clip(depth * 1000, 0, 65535).astype(np.uint16))
                f.write(json.dumps({'t': round(time.monotonic() - self._t0, 3), 'frame': name, 'phase': self.phase,
                                    'state': [state[j] for j in ARM],
                                    'action': [self.robot.last_cmd.get(j) for j in ARM]}) + '\n')
                self.n += 1
                nxt += self.period
                time.sleep(max(0.0, nxt - time.monotonic()))


def load_extrinsic(path):
    with open(path) as f:
        e = json.load(f)
    return np.array(e['R']), np.array(e['t'])


def calib_cam(robot, args):
    """Touch the rod tip onto a tape the camera has just located; >= 4 spots -> camera->arm transform."""
    home = robot.read()
    print('카메라 위치 보정: 작은 노란 테이프(1~2cm) 한 조각을 판 위 여러 곳으로 옮겨 가며 찍습니다.')
    print('지금 팔 자세를 "대기 자세"로 씁니다. 카메라를 가리지 않는 자세인지 확인하세요.')
    cam_pts, arm_pts = [], []
    while True:
        cmd = input(f'[{len(cam_pts)}개] 테이프를 새 위치에 두고 Enter, 다 찍었으면 q: ').strip().lower()
        if cmd == 'q':
            break
        tapes, _, _ = robot.detect()
        if not tapes:
            print('  노란 테이프를 못 찾았습니다. 조명/위치를 바꿔 보세요.')
            continue
        if len(tapes) > 1:
            print('  노란 것이 두 개 이상 보입니다. 테이프 하나만 두세요.')
            continue
        cam = tapes[0][0]
        print(f'  카메라: {fmt(cam)}')
        input('  팔 힘을 풉니다. 팔을 잡고 Enter... ')
        robot.unload()
        input('  용접봉 끝을 테이프 한가운데에 대고 Enter... ')
        tip = fk(robot.read(), args.tool)[0]
        robot.hold()
        robot.move_wait(home, 2.0)
        cam_pts.append(cam)
        arm_pts.append(tip)
        print(f'  팔: {fmt(tip)}')
        if len(cam_pts) >= 3:
            _, _, res = fit_rigid(cam_pts, arm_pts)
            print(f'  지금까지 오차: 평균 {res.mean() * 1000:.1f} mm, 최대 {res.max() * 1000:.1f} mm')
    if len(cam_pts) < 4:
        print('4곳 이상 찍어야 합니다. 저장하지 않았습니다.')
        return
    R, t, res = fit_rigid(cam_pts, arm_pts)
    with open(args.extrinsic, 'w') as f:
        json.dump({'R': R.tolist(), 't': t.tolist(), 'residual_mm': (res * 1000).round(1).tolist(),
                   'cam_points': np.array(cam_pts).tolist(), 'arm_points': np.array(arm_pts).tolist(),
                   'tool': args.tool, 'date': datetime.datetime.now().isoformat(timespec='seconds')}, f, indent=1)
    print(f'저장: {args.extrinsic}  (평균 오차 {res.mean() * 1000:.1f} mm, 최대 {res.max() * 1000:.1f} mm)')
    if res.max() > 0.006:
        print('오차가 큽니다. 테이프 중앙에 더 정확히 대고 다시 하거나, 높이가 다른 곳도 섞어 찍어 보세요.')


def episode(robot, args, R, t, home):
    tapes, rgb, depth = robot.detect()
    if len(tapes) != 2:
        print(f'노란 테이프가 {len(tapes)}개 보입니다. 정확히 두 개가 보여야 합니다.')
        return
    hover = np.array([0, 0, args.hover])
    a, b = (R @ tapes[i][0] + t + hover for i in range(2))       # left tape -> A, right tape -> B
    length = math.dist(a, b)
    print(f'A(왼쪽): {fmt(a)}\nB(오른쪽): {fmt(b)}\n직선 길이 {length * 100:.1f} cm')
    if length < 0.01:
        print('두 테이프가 너무 가깝습니다.')
        return
    path, step, used = plan_weld(a, b, args.tool, args.seg, args.lead, home, args.tilt)
    if path is None:
        print('팔이 이 선에 닿지 않습니다. 로봇을 판에 더 가깝게 두세요.')
        return
    lift = np.array([0, 0, args.lift])
    start = fk(path[0], args.tool)[0]
    above_a = ik(np.array(start) + lift, used, args.tool, path[0])
    above_b = ik(b + lift, used, args.tool, path[-1])
    if above_a is None or above_b is None:
        print('테이프 위로 들어 올린 자세에 닿지 않습니다. --lift 를 줄여 보세요.')
        return
    dt = step / args.speed
    print(f'용접봉 각도 {used:.0f}도, {len(path)}개 점, 예상 {len(path) * dt:.1f}초')
    cv2.imwrite('/tmp/auto_weld_detect.jpg', draw(rgb, [(m, uv) for _, uv, m in tapes], ['A', 'B']))
    if input('Enter=실행, s=건너뛰기 (탐지 화면: /tmp/auto_weld_detect.jpg): ').strip().lower() == 's':
        return

    ep_dir = os.path.join(args.out, datetime.datetime.now().strftime('ep_%Y%m%d_%H%M%S'))
    meta = {'tool': args.tool, 'speed': args.speed, 'tilt': used, 'hover': args.hover, 'lift': args.lift,
            'joints': ARM, 'K': robot.K.tolist(), 'R': R.tolist(), 't': t.tolist(), 'home': [home[j] for j in ARM],
            'tapes_px': [list(uv) for _, uv, _ in tapes], 'tapes_cam': [p.tolist() for p, _, _ in tapes],
            'A': a.tolist(), 'B': b.tolist(), 'path': [[p[j] for j in ARM] for p in path]}
    with Recorder(robot, ep_dir, args.rate) as rec:
        cv2.imwrite(os.path.join(ep_dir, 'detect.jpg'), draw(rgb, [(m, uv) for _, uv, m in tapes], ['A', 'B']))
        rec.phase = 'approach'
        robot.move_wait(above_a, 2.0)
        rec.phase = 'weld'
        robot.run_path(path, dt)
        rec.phase = 'retract'
        robot.move_wait(above_b, 1.0)
        robot.move_wait(home, 2.0)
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
    ap.add_argument('--tilt', type=float, default=160, help='preferred torch angle from vertical (deg, 180 = straight down)')
    ap.add_argument('--hover', type=float, default=0.003, help='tip height above the tape while welding (m)')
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
        if args.mode == 'calib-cam':
            calib_cam(robot, args)
            return
        if not os.path.exists(args.extrinsic):
            print(f'{args.extrinsic} 가 없습니다. 먼저 python3 auto_weld.py calib-cam 을 하세요.')
            return
        R, t = load_extrinsic(args.extrinsic)
        home = robot.read()
        print('지금 팔 자세를 대기 자세로 씁니다 (카메라를 가리지 않아야 합니다).')
        while input('\nEnter=탐지, q=종료: ').strip().lower() != 'q':
            episode(robot, args, R, t, home)
    except KeyboardInterrupt:
        pass
    finally:
        robot.close()


if __name__ == '__main__':
    main()
