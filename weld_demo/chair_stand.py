#!/usr/bin/env python3
"""ㄴ자 용접판 받침대: 파이프로 만든 의자 모양. 좌판에 판 바닥면이 얹히고 등받이가 세운 벽 뒤를 받친다.

판(기본값): 길이 605 mm, 바닥면 깊이 123 mm, 벽 높이 202 mm. 판과 받침대 사이 유격은 --clearance(기본 3 mm).
60.5 cm 는 프린터 베드(256 mm)보다 길어서 조각으로 나눈다:
  - 옆 프레임(의자 옆모습: 앞다리, 좌판 옆대, 뒷다리+등받이 기둥, 아랫대) 4 장. 평평하게 눕혀 출력.
    파이프 단면은 둥글고 아래/위만 살짝 깎아(아래 0.3r) 서포트 없이 나온다.
    바깥 프레임 2 장은 좌판 옆대가 판 바닥보다 --lip 만큼 높아서 판이 옆으로 미끄러지지 않게 막는다.
  - 가로 파이프 15 개(칸 3 개 x 5 개: 좌판 앞/뒤, 등받이 중간/위, 아래 뒤). 세워서 출력.
    양 끝 핀을 프레임 구멍에 끼우고 순간접착제/에폭시로 붙인다.
단위 mm. 좌표: x 판 길이 방향, y 0 = 판 앞 모서리 → + 가 벽 쪽(뒤), z 위.

  pip install manifold3d trimesh matplotlib
  python3 chair_stand.py -o chair_stand        # chair_stand/ 에 STL 과 미리보기 PNG
"""
import argparse
import math
import os

import numpy as np
import trimesh
from manifold3d import Manifold

BED = 256
SEG = 48


def bar(p0, p1, r):
    """p0 -> p1 원기둥."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    L = float(np.linalg.norm(d))
    z = d / L
    a = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
    x = np.cross(a, z); x /= np.linalg.norm(x)
    y = np.cross(z, x)
    m = np.column_stack([x, y, z, p0])
    return Manifold.cylinder(L, r, r, SEG).transform(m)


def x_cyl(y, z, r, x0, x1):
    """x 방향 원기둥 (구멍, 가로 파이프)."""
    return bar((x0, y, z), (x1, y, z), r)


class Layout:
    def __init__(self, a):
        self.a = a
        r = self.r = a.tube / 2
        self.cut_b, self.cut_t = 0.3 * r, a.flat_top        # 아래 0.3r 깎으면 남은 아랫면 기울기 <= 45도
        self.T = 2 * r - self.cut_b - self.cut_t             # 프레임 두께(x)
        self.peg_len = self.T / 2 - 0.5                      # 가운데 프레임에서 양쪽 핀이 안 부딪치게
        c = a.clearance
        self.seat = a.seat                                   # 좌판 윗면 = 판 바닥 높이
        self.y_front = r                                     # 앞다리 앞면이 판 앞 모서리와 같은 선
        self.y_post = a.depth + c + r                        # 등받이 기둥 앞면이 판 벽 뒷면에서 c 떨어짐
        self.y_seat_back = a.depth - r - 2                   # 뒤쪽 좌판 파이프: 벽 바로 아래
        self.z_rail = self.seat - r                          # 좌판 파이프 중심
        self.z_top = self.seat + a.back                      # 등받이 맨 위
        self.z_low = a.low
        # 프레임 중심 x 위치: 바깥 프레임 안쪽 면이 판 끝에서 c 떨어짐
        half = a.length / 2 + c + self.T / 2
        self.xs = np.linspace(-half, half, a.bays + 1)
        self.gap = self.xs[1] - self.xs[0] - self.T          # 가로 파이프 몸통 길이
        # 가로 파이프 자리 (y, z)
        self.cross = [
            ('좌판 앞', self.y_front, self.z_rail),
            ('좌판 뒤', self.y_seat_back, self.z_rail),
            ('등받이 중간', self.y_post, (self.seat + self.z_top - r) / 2),
            ('등받이 위', self.y_post, self.z_top - r),
            ('아래 뒤', self.y_post, self.z_low),
        ]

    def frame(self, outer):
        """옆 프레임 하나. x 중심 0, 평평한 아랫면이 x = -T/2."""
        a, r = self.a, self.r
        yf, yb = self.y_front, self.y_post
        nodes = [(yf, 0), (yf, self.z_rail), (yb, 0), (yb, self.z_top - r), (yb, self.z_rail),
                 (yf, self.z_low), (yb, self.z_low)]
        segs = [((yf, -r), (yf, self.z_rail)),             # 앞다리
                ((yb, -r), (yb, self.z_top - r)),          # 뒷다리 + 등받이 기둥
                ((yf, self.z_rail), (yb, self.z_rail)),    # 좌판 옆대
                ((yf, self.z_low), (yb, self.z_low))]      # 아랫대
        if outer:                                          # 판 옆 막이: 좌판 옆대를 lip 만큼 위로 겹쳐 올림
            zl = self.seat + a.lip - r
            segs.append(((yf, zl), (yb, zl)))
            nodes += [(yf, zl), (yb, zl)]
        parts = [bar((0, *p), (0, *q), r) for p, q in segs]
        parts += [Manifold.sphere(r, SEG).translate([0, y, z]) for y, z in nodes]
        m = _union(parts)
        # 아래/위 납작하게, 바닥 z=0 으로 자름
        x0, x1 = -r + self.cut_b, r - self.cut_t
        big = 1000
        m = m ^ Manifold.cube([x1 - x0, big, big]).translate([x0, -big / 2, 0])
        holes = [x_cyl(y, z, a.peg / 2 + a.fit, -r - 1, r + 1) for _, y, z in self.cross]
        m = m - _union(holes)
        return m.translate([-(x0 + x1) / 2, 0, 0])

    def tube(self):
        """가로 파이프. 몸통 길이 gap, 양 끝 핀(모서리 0.8 mm 모따기). z 방향으로 세움."""
        a, r = self.a, self.r
        pl, pr = self.peg_len, a.peg / 2
        ch = 0.8
        body = Manifold.cylinder(self.gap, r, r, SEG).translate([0, 0, pl])
        peg = Manifold.cylinder(pl - ch, pr, pr, SEG).translate([0, 0, ch]) + \
            Manifold.cylinder(ch, pr - ch, pr, SEG)
        top = Manifold.cylinder(pl - ch, pr, pr, SEG) + \
            Manifold.cylinder(ch, pr, pr - ch, SEG).translate([0, 0, pl - ch])
        return body + peg + top.translate([0, 0, pl + self.gap])


def _union(parts):
    m = parts[0]
    for p in parts[1:]:
        m = m + p
    return m



def to_tm(m):
    mesh = m.to_mesh()
    return trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts))


def plate_mesh(a, th=3.0):
    """미리보기용 ㄴ자 판 (두께는 임의 3 mm)."""
    base = trimesh.creation.box([a.length, a.depth, th])
    base.apply_translation([0, a.depth / 2, a.seat + th / 2])
    wall = trimesh.creation.box([a.length, th, a.wall])
    wall.apply_translation([0, a.depth - th / 2, a.seat + a.wall / 2])
    return trimesh.util.concatenate([base, wall])


def render(meshes, path, elev, azim):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(9, 7), dpi=130)
    ax = fig.add_subplot(projection='3d')
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for tm, color, alpha in meshes:
        light = np.array([0.3, -0.5, 0.8]); light /= np.linalg.norm(light)
        shade = 0.45 + 0.55 * np.clip(tm.face_normals @ light, 0, 1)
        fc = np.array(matplotlib.colors.to_rgb(color))[None, :] * shade[:, None]
        pc = Poly3DCollection(tm.triangles, facecolors=np.c_[fc, np.full(len(fc), alpha)], linewidths=0)
        ax.add_collection3d(pc)
        lo, hi = np.minimum(lo, tm.bounds[0]), np.maximum(hi, tm.bounds[1])
    c, s = (lo + hi) / 2, (hi - lo).max() / 2 * 0.62
    ax.set_xlim(c[0] - s, c[0] + s); ax.set_ylim(c[1] - s, c[1] + s); ax.set_zlim(c[2] - s, c[2] + s)
    ax.set_box_aspect((1, 1, 1)); ax.view_init(elev, azim); ax.set_axis_off()
    fig.tight_layout(); fig.savefig(path); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--length', type=float, default=605.0, help='판 길이 (mm)')
    ap.add_argument('--depth', type=float, default=123.0, help='판 바닥면 깊이, 앞 모서리 ~ 벽 뒷면 (mm)')
    ap.add_argument('--wall', type=float, default=202.0, help='판 벽 높이 (mm, 미리보기용)')
    ap.add_argument('--clearance', type=float, default=3.0, help='판과 받침대 사이 유격 (mm)')
    ap.add_argument('--seat', type=float, default=120.0, help='바닥 ~ 좌판 윗면(판 바닥) 높이 (mm)')
    ap.add_argument('--back', type=float, default=105.0, help='좌판 윗면 ~ 등받이 맨 위 (mm)')
    ap.add_argument('--low', type=float, default=40.0, help='아랫대 중심 높이 (mm)')
    ap.add_argument('--lip', type=float, default=10.0, help='바깥 프레임 옆 막이가 판 바닥보다 높은 정도 (mm)')
    ap.add_argument('--tube', type=float, default=24.0, help='파이프 바깥지름 (mm)')
    ap.add_argument('--peg', type=float, default=12.0, help='핀 지름 (mm)')
    ap.add_argument('--fit', type=float, default=0.2, help='구멍 반지름 여유 (mm). 헐거우면 0.1, 빡빡하면 0.3')
    ap.add_argument('--flat-top', type=float, default=1.6, help='프레임 윗면 납작하게 깎는 양 (mm)')
    ap.add_argument('--bays', type=int, default=3, help='칸 수 (프레임은 칸+1 장)')
    ap.add_argument('-o', '--out', default='chair_stand')
    a = ap.parse_args()

    L = Layout(a)
    tube_total = L.gap + 2 * L.peg_len
    frame_h, frame_d = L.z_top, L.y_post + L.r
    if tube_total > BED or max(frame_h, frame_d) > BED:
        raise SystemExit(f'베드 초과: 파이프 {tube_total:.0f} mm, 프레임 {frame_d:.0f} x {frame_h:.0f} mm. '
                         '--bays 를 늘리거나 --seat/--back 을 줄일 것')
    if a.back + a.seat > a.seat + a.wall:
        raise SystemExit('등받이가 판 벽보다 높음')

    os.makedirs(a.out, exist_ok=True)
    f_out, f_in, tube = L.frame(True), L.frame(False), L.tube()

    def flat(m):   # 출력 자세: 납작한 면(x 최소)을 바닥으로
        tm = to_tm(m)
        tm.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0]))
        tm.apply_translation(-tm.bounds[0])
        return tm

    parts = {'frame_outer.stl': (flat(f_out), 2), 'frame_inner.stl': (flat(f_in), a.bays - 1),
             'tube.stl': (to_tm(tube), 5 * a.bays)}
    for name, (tm, n) in parts.items():
        tm.export(os.path.join(a.out, name))
        e = tm.bounds[1] - tm.bounds[0]
        print(f'{name:16s} x{n:<2d} {e[0]:5.1f} x {e[1]:5.1f} x {e[2]:5.1f} mm  watertight={tm.is_watertight}  '
              f'{tm.volume / 1000:5.1f} cm3')

    # 조립 미리보기
    asm = []
    for i, x in enumerate(L.xs):
        outer = i in (0, len(L.xs) - 1)
        tm = to_tm(f_out if outer else f_in); tm.apply_translation([x, 0, 0]); asm.append(tm)
    for i in range(a.bays):
        x0 = L.xs[i] + L.T / 2
        for _, y, z in L.cross:
            tm = to_tm(x_cyl(y, z, L.r, x0, x0 + L.gap)); asm.append(tm)
    stand = trimesh.util.concatenate(asm)
    stand.export(os.path.join(a.out, 'assembly.stl'))
    plate = plate_mesh(a)
    for tag, el, az in (('front', 22, -70), ('side', 5, 0), ('back', 25, 120)):
        render([(stand, '#9aa4b0', 1.0), (plate, '#d08a3a', 0.55)], os.path.join(a.out, f'preview_{tag}.png'), el, az)
    e = stand.bounds[1] - stand.bounds[0]
    print(f'조립 크기 {e[0]:.0f} x {e[1]:.0f} x {e[2]:.0f} mm, 판 바닥 높이 {a.seat:.0f} mm, '
          f'가로 파이프 몸통 {L.gap:.1f} mm + 핀 {L.peg_len:.1f} mm x 2')


if __name__ == '__main__':
    main()
