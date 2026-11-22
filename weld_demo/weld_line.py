#!/usr/bin/env python3
# encoding: utf-8
"""Teach two points by hand, then move the weld-rod tip in a straight line A -> B.
Also measures the rod length (--calibrate).

Usage (on the robot):  python3 weld_line.py [--tool 0.1425] [--speed 0.01]
                       python3 weld_line.py --calibrate
"""
import argparse
import math

import numpy as np
import rclpy

from rospider_arm import ARM, DEG_PER_PULSE, TOOL, YAW, Arm, fk, fmt, plan_weld


def solve_tool(samples):
    """Same physical tip point touched with different arm poses -> least-squares tool length.
    Each pose gives wrist W and rod direction u with W + L*u = P; unknowns P (3) and L."""
    rows, rhs = [], []
    for p in samples:
        w, a3 = fk(p, 0.0)
        yaw = math.radians(DEG_PER_PULSE * (p[YAW] - 500))
        t = math.radians(a3)
        u = (math.sin(t) * math.cos(yaw), math.sin(t) * math.sin(yaw), math.cos(t))
        for i in range(3):
            row = [0.0, 0.0, 0.0, -u[i]]
            row[i] = 1.0
            rows.append(row)
            rhs.append(w[i])
    sol = np.linalg.lstsq(np.array(rows), np.array(rhs), rcond=None)[0]
    tool = float(sol[3])
    spread = max(math.dist(fk(p, tool)[0], sol[:3]) for p in samples)
    return tool, spread


def calibrate(arm):
    print('용접봉 끝을 책상 위 한 점(예: 펜으로 찍은 점)에 대고, 끝은 그대로 둔 채 팔 각도만 바꿔 가며 찍습니다.')
    input('팔을 손으로 잡고 Enter... ')
    arm.unload()
    samples = []
    while True:
        cmd = input(f'[{len(samples)}개] 끝을 같은 점에 대고 Enter, 다 찍었으면 q: ').strip().lower()
        if cmd == 'q':
            break
        samples.append(arm.read())
    arm.hold()
    tilts = [fk(p, 0.0)[1] for p in samples]
    if len(samples) < 3 or max(tilts) - min(tilts) < 20:
        print('용접봉 각도를 20도 이상 다르게 해서 3번 이상 찍어 주세요.')
        return
    tool, spread = solve_tool(samples)
    print(f'측정된 용접봉 길이: {tool * 100:.1f} cm (오차 범위 약 {spread * 1000:.1f} mm)')
    print(f'rospider_arm.py 의 TOOL 을 {tool:.4f} 로 바꾸거나 --tool {tool:.4f} 로 실행하세요.')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tool', type=float, default=TOOL, help='joint4 axis -> rod tip (m)')
    ap.add_argument('--speed', type=float, default=0.01, help='tip speed along the line (m/s)')
    ap.add_argument('--seg', type=float, default=0.008, help='waypoint spacing (m); servos interpolate between')
    ap.add_argument('--lead', type=float, default=0.01, help='run-up before the start point (m), takes up backlash')
    ap.add_argument('--calibrate', action='store_true', help='measure the rod length, then exit')
    args = ap.parse_args()

    rclpy.init()
    arm = Arm('weld_line')
    try:
        if args.calibrate:
            calibrate(arm)
            return
        print('팔 모터(19~22) 힘을 풉니다. 팔이 떨어지지 않게 손으로 잡고 있으세요.')
        input('준비되면 Enter... ')
        arm.unload()
        points = []
        for name in ('A', 'B'):
            input(f'용접봉 끝을 점 {name}에 두고 Enter... ')
            p = arm.read()
            points.append((p, fk(p, args.tool)))
            print(f'  {name}: {fmt(*points[-1][1])}  pulses={p}')
        arm.hold()

        (pa, (a, ta)), (_, (b, _)) = points
        if math.dist(a, b) < 0.005:
            print('A와 B가 거의 같은 위치입니다. 더 떨어뜨려 찍어 주세요.')
            return
        path, step, used = plan_weld(a, b, args.tool, args.seg, args.lead, pa, ta)
        if path is None:
            print('어떤 용접봉 각도로도 직선 끝까지 닿지 않습니다. A/B를 더 가깝게 다시 찍어 주세요.')
            return
        dt = step / args.speed
        print(f'직선 길이 {math.dist(a, b) * 100:.1f} cm, 용접봉 각도 {used:.0f}도, '
              f'{len(path)}개 점(점당 {dt:.2f}초), 예상 {len(path) * dt:.1f}초')
        while input('Enter=실행, q=종료: ').strip().lower() != 'q':
            arm.run_path(path, dt)
            print('완료')
    except KeyboardInterrupt:
        pass
    finally:
        arm.close()


if __name__ == '__main__':
    main()
