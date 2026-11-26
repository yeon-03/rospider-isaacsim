#!/usr/bin/env python3
"""ㄴ자 용접판 받침대: 비계/배관 클램프(Kee Klamp 류) 느낌의 파이프 의자. STL 생성기.

판(기본값): 길이 605 mm, 바닥면 깊이 123 mm, 벽 높이 202 mm. 판 바닥 높이 130 mm.
판 바닥면은 앞쪽 모서리 피팅 윗면과 뒤 기둥 피팅의 앞 소켓 윗면에 얹히고, 세운 벽 뒤에 등받이가 있다.
유격(--clearance, 기본 3 mm): 벽 뒷면 ~ 등받이 피팅, 판 양 끝 ~ 바깥 옆 막이 기둥.

부품은 전부 따로 출력해 조립한다 (60.5 cm 는 베드 256 mm 보다 길어서):
  - pipe_*.stl : 속 빈 직관. 세워서 출력.
  옆 프레임(앞다리, 뒷다리+등받이 기둥, 좌판 옆대, 아랫대) 4 개를 가로 파이프 3 줄(좌판 앞/뒤, 등받이 위)이 잇는다.
  - fit_*.stl  : 피팅(엘보, 티, 크로스, 바닥 플랜지, 캡). 조립 자세 그대로 출력.
                 가로 소켓 구멍은 위쪽이 45도로 뾰족한 눈물방울 모양이라 구멍 안 서포트는 필요 없다.
                 바깥 아랫면은 서포트 필요(트리 서포트, 베드에서만).
                 소켓마다 육각 볼트 머리 모양 돌기가 있고, 가운데 Ø3.3 구멍에 M4 볼트를 박으면
                 파이프를 실제로 조여 고정한다(접착제만 써도 됨).
  - lip_clip.stl : 앞 턱. 좌판 앞 가로 파이프에 아래에서 딸깍 끼우면 판 앞 모서리 앞에 턱이 서서
                 판이 앞으로 미끄러지거나 넘어오지 않는다. 옆으로 눕혀 출력(서포트 없음).
단위 mm. 좌표: x 판 길이 방향, y 0 = 판 앞 모서리 → + 가 벽 쪽(뒤), z 위.

  pip install manifold3d trimesh matplotlib numba
  python3 chair_stand.py -o chair_stand
"""
import argparse
import os
from collections import defaultdict

import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold

BED = 256
SEG = 48
AX = {'+x': (1, 0, 0), '-x': (-1, 0, 0), '+y': (0, 1, 0), '-y': (0, -1, 0), '+z': (0, 0, 1), '-z': (0, 0, -1)}
NEG = {'+x': '-x', '-x': '+x', '+y': '-y', '-y': '+y', '+z': '-z', '-z': '+z'}


def frame_to(z_dir, up_hint=(0, 0, 1)):
    """로컬 z 를 z_dir 로 보내는 회전. 로컬 y 는 가능하면 월드 +z 쪽."""
    z = np.asarray(z_dir, float); z /= np.linalg.norm(z)
    u = np.asarray(up_hint, float)
    if abs(z @ u) > 0.9:
        u = np.array([0, 1.0, 0])
    x = np.cross(u, z); x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def place(m, R, t):
    return m.transform(np.column_stack([R, np.asarray(t, float)]))


def cyl_along(d, r, start, end, center=(0, 0, 0), seg=SEG):
    """center 에서 d 방향으로 start..end 구간 원기둥."""
    return place(Manifold.cylinder(end - start, r, r, seg).translate([0, 0, start]), frame_to(d), center)


def teardrop_along(d, r, start, end, center=(0, 0, 0)):
    """가로 구멍용: 단면 위쪽이 45도로 뾰족한 원. 세로면 그냥 원."""
    if abs(d[2]) > 0.5:
        return cyl_along(d, r, start, end, center)
    cs = CrossSection.circle(r, SEG) + CrossSection.square([r, r]).rotate(45)
    cs = cs ^ CrossSection.square([2 * r + 2, 2 * r + 2.5]).translate([-r - 1, -r - 1])   # 뾰족 끝은 r+1.5 에서 자름 (피팅 벽 안 뚫게)
    return place(Manifold.extrude(cs, end - start).translate([0, 0, start]), frame_to(d), center)


class Stand:
    def __init__(self, a):
        self.a = a
        r = self.r = a.pipe / 2
        self.Rf = r + a.wall                               # 피팅 바깥 반지름
        Ro = self.Rf + 0.8                                 # 소켓 끝 테두리까지 (배치는 이 값 기준)
        self.rc = r + 1.0                                  # 피팅 가운데 막힌 부분 반지름 (구멍 시작)
        self.sock = a.socket                               # 소켓 깊이
        self.E = self.rc + self.sock                       # 소켓 끝까지 거리
        c = a.clearance
        zs = self.z_seat = a.seat - Ro                # 좌판 노드: 피팅 윗면 = 판 바닥
        yf = self.y_front = Ro
        yb = self.y_post = a.depth + c + Ro
        ys = (yf + yb) / 2                                 # 바깥 프레임 뒤쪽 옆 막이 위치
        # 아랫대는 바닥 플랜지 피팅의 옆 소켓으로 바로 잇는다(썰매 모양). 다리 중간에 피팅을 하나 더 넣으면
        # 판 바닥 130 mm 안에 피팅 3 개(각 48 mm)가 들어갈 자리가 없어서 서로 겹쳤음.
        # 파이프 길이 종류를 줄이려고 다리 = 등받이 기둥(75 mm 파이프), 옆 막이 기둥 = 좌판 옆대 반 토막 간격으로 맞춤.
        # 바닥 노드가 Ro 보다 낮아지면 옆 소켓 바깥 아랫부분은 바닥 높이에서 평평하게 잘린다.
        half_rail = (yb - yf) / 2
        if a.stop is None:
            a.stop = half_rail
        zt = a.seat + a.back - Ro
        zf = self.z_foot = zs - (zt - zs)                  # 바닥 노드(아랫대 중심) 높이
        if zf - (r + a.fit) < 2.0:
            raise SystemExit(f'바닥 아랫대 구멍이 바닥에 너무 가까움(중심 {zf:.1f} mm). --back 을 줄일 것')
        zcap = zs + a.stop
        half = a.length / 2 + c + Ro                  # 바깥 옆 막이 기둥 안쪽 면 = 판 끝 + c
        self.xs = np.linspace(-half, half, a.bays + 1)

        nodes = {}                                         # (x,y,z) -> set(outlets)
        edges = []

        def link(p, q):
            d = np.subtract(q, p); k = int(np.argmax(np.abs(d)))
            s = '+-'[int(d[k] < 0)] + 'xyz'[k]
            nodes.setdefault(p, set()).add(s); nodes.setdefault(q, set()).add(NEG[s])
            edges.append((p, q))

        for i, x in enumerate(self.xs):
            x = float(x)
            outer = i in (0, a.bays)
            P = lambda y, z: (x, float(y), float(z))  # noqa: E731
            for p, q in [(P(yf, zf), P(yf, zs)),                                   # 앞다리
                         (P(yb, zf), P(yb, zs)),                                   # 뒷다리
                         (P(yb, zs), P(yb, zt)),                                   # 등받이 기둥
                         (P(yf, zf), P(yb, zf))]:                                   # 아랫대 (바닥)
                link(p, q)
            if outer:                                      # 좌판 옆대 중간에 옆 막이 기둥 + 캡
                link(P(yf, zs), P(ys, zs)); link(P(ys, zs), P(yb, zs))
                link(P(yf, zs), P(yf, zcap)); link(P(ys, zs), P(ys, zcap))
            else:
                link(P(yf, zs), P(yb, zs))
        for i in range(a.bays):                            # 가로 파이프
            x0, x1 = float(self.xs[i]), float(self.xs[i + 1])
            for y, z in [(yf, zs), (yb, zs), (yb, zt)]:
                link((x0, float(y), float(z)), (x1, float(y), float(z)))
        self.nodes, self.edges = nodes, edges
        self.feet = {n for n in nodes if abs(n[2] - zf) < 1e-6}
        self.caps = {n for n in nodes if abs(n[2] - zcap) < 1e-6}
        self.seat_nodes = {n for n in nodes if abs(n[2] - zs) < 1e-6}
        self.center = np.mean(list(nodes), axis=0)

    def boss_dir(self, node, s):
        """소켓 s 의 볼트 돌기 방향: 바깥쪽 y → 아래 → 바깥 x → 나머지. 다른 출구, 판이 얹히는 윗면, 판 벽 쪽은 피함."""
        outs = self.nodes[node]
        out_y = '-y' if node[1] < self.center[1] else '+y'
        out_x = '-x' if node[0] < self.center[0] else '+x'
        for p in [out_y, '-z', out_x, NEG[out_x], NEG[out_y], '+z']:
            if self.boss_ok(node, s, p):
                return p
        return None

    def boss_ok(self, node, s, p):
        """돌기 방향 p 가 이 자리에서 괜찮은지: 다른 출구, 판이 얹히는 윗면, 판 벽 쪽, 바닥은 안 됨."""
        if p is None:
            return True
        if p[1] == s[1] or p in self.nodes[node]:
            return False
        if p == '+z' and (node in self.seat_nodes or node in self.caps):
            return False
        if p == '-y' and node[1] > self.center[1] and node[2] >= self.z_seat:   # 등받이 앞 = 판 벽 쪽
            return False
        if p == '-z' and (node in self.feet or node in self.caps):
            return False
        inward = '+x' if node[0] < self.center[0] else '-x'
        if p == inward and abs(abs(node[0]) - abs(self.xs[0])) < 1e-6 and (s == '+z' or node in self.caps):
            return False                                    # 옆 막이 기둥에서 판 끝 쪽
        return True

    def fitting(self, node, boss=None):
        """node 를 원점으로 한 피팅. boss: {소켓: 돌기 방향} (없으면 boss_dir). 반환: (Manifold, 종류 이름)."""
        a, r, Rf, rc, E = self.a, self.r, self.Rf, self.rc, self.E
        socks = sorted(self.nodes[node])
        rb = r + a.fit
        foot, cap = node in self.feet, node in self.caps
        body = Manifold.sphere(Rf, SEG)
        holes = []
        for s in socks:
            d = AX[s]
            body += cyl_along(d, Rf, 0, E)
            body += cyl_along(d, Rf + 0.8, E - 2.5, E)                 # 소켓 끝 테두리
            holes.append(teardrop_along(d, rb, rc, E + 1))
            p = boss[s] if boss is not None else self.boss_dir(node, s)
            if p is not None:                                         # 육각 볼트 머리 돌기 + M4 구멍
                at = np.array(d, float) * (rc + self.sock / 2)
                body += cyl_along(AX[p], 5.0, 0, Rf + 2.0, at, 32)
                body += place(Manifold.extrude(CrossSection.circle(4.2, 6), 2.5), frame_to(AX[p]),
                              at + np.array(AX[p], float) * (Rf + 2.0))
                holes.append(cyl_along(AX[p], 1.65, 0, Rf + 6, at, 16))
        if foot:                                                      # 바닥 플랜지: 노드 아래 z_foot 가 바닥
            zb, w = -self.z_foot, 58
            plate = Manifold.extrude(CrossSection.square([w - 12, w - 12], center=True).offset(6, circular_segments=32),
                                     a.flange).translate([0, 0, zb])
            body = (body + plate) ^ Manifold.cube([200, 200, 200]).translate([-100, -100, zb])
            for sx in (1, -1):
                holes.append(cyl_along((0, 0, 1), 3.0, -1, a.flange + 1, (sx * (w / 2 - 9), -sx * (w / 2 - 9), zb), 24))
            kind = 'foot'
        elif cap:
            kind = 'cap'
        elif len(socks) == 2 and socks[0][1] == socks[1][1]:
            kind = 'coupler'
        else:
            kind = {2: 'elbow', 3: 'tee', 4: 'cross'}.get(len(socks), f'{len(socks)}way')
        return body - _union(holes), kind

    def pipe_span(self, p, q):
        """파이프 길이, p 에서 시작 거리."""
        D = float(np.linalg.norm(np.subtract(q, p)))
        return D - 2 * self.rc - 1.0, self.rc + 0.5

    def lip_clip(self):
        """앞 턱: 좌판 앞 가로 파이프에 아래에서 끼우는 C 클립 + 판 앞 모서리 앞에 서는 턱.
        단면(y, z; 파이프 중심 원점)을 x 로 --lip-w 만큼 뽑은 모양이라 옆으로 눕혀 서포트 없이 출력."""
        a, r = self.a, self.r
        ri, ro = r + a.fit, r + a.wall - 0.8                      # 바깥이 판 바닥(=Ro)보다 낮게
        z_plate = self.y_front                                    # 파이프 중심 ~ 판 바닥 (= Ro)
        y_in = -self.y_front - a.clearance                        # 턱 안쪽 면: 판 앞 모서리 - 유격
        t = a.lip_t
        cs = CrossSection.circle(ro, SEG) - CrossSection.circle(ri, SEG)
        half = a.snap / 2                                         # 아래 열린 폭 (파이프보다 좁아서 딸깍 끼워짐)
        cs = cs - CrossSection.square([2 * half, ro + 1]).translate([-half, -ro - 1])
        cs = cs + CrossSection.square([-y_in + t - ri * 0.6, 8]).translate([y_in - t, -4])     # 다리
        cs = cs + CrossSection.square([t, z_plate + a.lip_h + 4]).translate([y_in - t, -4])   # 턱
        cs = cs - CrossSection.circle(ri, SEG)
        return Manifold.extrude(cs, a.lip_w)

    def pipe(self, L):
        r, ri = self.r, self.r - self.a.pipe_wall
        return Manifold.cylinder(L, r, r, SEG) - Manifold.cylinder(L + 2, ri, ri, SEG).translate([0, 0, -1])


def _union(parts):
    m = parts[0]
    for p in parts[1:]:
        m = m + p
    return m


def to_tm(m):
    mesh = m.to_mesh()
    return trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts))


def plate_mesh(a, th=3.0):
    base = trimesh.creation.box([a.length, a.depth, th])
    base.apply_translation([0, a.depth / 2, a.seat + th / 2])
    wall = trimesh.creation.box([a.length, th, a.wall_h])
    wall.apply_translation([0, a.depth - th / 2, a.seat + a.wall_h / 2])
    return trimesh.util.concatenate([base, wall])


def _raster():
    from numba import njit

    @njit(cache=True)
    def rast(P, Z, W, H, zbuf, fid, base):
        for t in range(P.shape[0]):
            x0, y0, x1, y1, x2, y2 = P[t, 0, 0], P[t, 0, 1], P[t, 1, 0], P[t, 1, 1], P[t, 2, 0], P[t, 2, 1]
            area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
            if abs(area) < 1e-12:
                continue
            xa, xb = max(int(min(x0, x1, x2)), 0), min(int(max(x0, x1, x2)) + 1, W - 1)
            ya, yb = max(int(min(y0, y1, y2)), 0), min(int(max(y0, y1, y2)) + 1, H - 1)
            for py in range(ya, yb + 1):
                for px in range(xa, xb + 1):
                    cx, cy = px + 0.5, py + 0.5
                    w0 = ((x1 - cx) * (y2 - cy) - (x2 - cx) * (y1 - cy)) / area
                    w1 = ((x2 - cx) * (y0 - cy) - (x0 - cx) * (y2 - cy)) / area
                    w2 = 1.0 - w0 - w1
                    if w0 < 0 or w1 < 0 or w2 < 0:
                        continue
                    z = w0 * Z[t, 0] + w1 * Z[t, 1] + w2 * Z[t, 2]
                    if z < zbuf[py, px]:
                        zbuf[py, px] = z
                        fid[py, px] = base + t
    return rast


def render(meshes, path, elev, azim, zoom=0.62, size=(9, 7), ss=2, labels=None, center=None):
    """정사영 z-버퍼 렌더 (반투명은 맨 위 한 겹만). meshes: [(trimesh, 색, alpha)]"""
    import matplotlib
    import matplotlib.pyplot as plt
    rast = _raster()
    W, H = int(size[0] * 130 * ss), int(size[1] * 130 * ss)
    el, az = np.radians(elev), np.radians(azim)
    view = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])   # 카메라 쪽 방향
    right = np.cross([0, 0, 1.0], view); right /= np.linalg.norm(right)
    up = np.cross(view, right)
    lo = np.min([m.bounds[0] for m, _, _ in meshes], axis=0); hi = np.max([m.bounds[1] for m, _, _ in meshes], axis=0)
    c, s = (lo + hi) / 2, (hi - lo).max() / 2 * zoom
    if center is not None:
        c = np.asarray(center, float)
    scale = min(W, H) / (2 * s) / 1.25
    light = np.array([0.35, -0.55, 0.75]); light /= np.linalg.norm(light)

    def layer(group):
        zbuf = np.full((H, W), np.inf); fid = np.full((H, W), -1, np.int64)
        cols, base = [], 0
        for tm, color, _ in group:
            v = tm.vertices - c
            P = np.stack([W / 2 + (v @ right) * scale, H / 2 - (v @ up) * scale], -1)[tm.faces]
            Z = -(v @ view)[tm.faces]
            rast(np.ascontiguousarray(P), np.ascontiguousarray(Z), W, H, zbuf, fid, base)
            n = tm.face_normals
            n = np.where((n @ view)[:, None] < 0, -n, n)
            sh = 0.30 + 0.55 * np.clip(n @ light, 0, 1) + 0.15 * np.clip(n @ view, 0, 1)
            cols.append(np.array(matplotlib.colors.to_rgb(color))[None] * sh[:, None])
            base += len(tm.faces)
        cols = np.concatenate(cols)
        img = np.ones((H, W, 3))
        img[fid >= 0] = cols[fid[fid >= 0]]
        return img, zbuf

    solid = [m for m in meshes if m[2] >= 1]
    img, zb = layer(solid)
    for m in meshes:
        if m[2] < 1:
            timg, tz = layer([m])
            mask = tz < zb
            img[mask] = img[mask] * (1 - m[2]) + timg[mask] * m[2]
    img = img.reshape(H // ss, ss, W // ss, ss, 3).mean((1, 3))
    if not labels:
        plt.imsave(path, np.clip(img, 0, 1))
        return
    fig = plt.figure(figsize=size, dpi=130)
    ax = fig.add_axes([0, 0, 1, 1]); ax.imshow(np.clip(img, 0, 1)); ax.set_axis_off()
    for pt, text, color in labels:
        v = np.asarray(pt, float) - c
        u, w = (W / 2 + (v @ right) * scale) / ss, (H / 2 - (v @ up) * scale) / ss
        py, px = int(w * ss), int(u * ss)
        if 0 <= py < H and 0 <= px < W and -(v @ view) > zb[py, px] + 2.5 * 22:   # 다른 부품 뒤에 가려진 자리는 생략
            continue
        ax.text(u, w, text, ha='center', va='center', fontsize=9, fontweight='bold', color='white',
                bbox=dict(boxstyle='round,pad=0.2', fc=color, ec='none', alpha=0.9))
    fig.savefig(path); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--length', type=float, default=605.0, help='판 길이 (mm)')
    ap.add_argument('--depth', type=float, default=123.0, help='판 바닥면 깊이, 앞 모서리 ~ 벽 뒷면 (mm)')
    ap.add_argument('--wall-h', type=float, default=202.0, help='판 벽 높이 (mm, 미리보기용)')
    ap.add_argument('--clearance', type=float, default=3.0, help='판과 받침대 사이 유격 (mm)')
    ap.add_argument('--seat', type=float, default=130.0, help='바닥 ~ 판 바닥면 높이 (mm)')
    ap.add_argument('--back', type=float, default=100.0, help='판 바닥면 ~ 등받이 맨 위 (mm)')
    ap.add_argument('--stop', type=float, default=None, help='옆 막이 기둥 높이(좌판 노드 ~ 캡 노드, mm). 기본: 자동')
    ap.add_argument('--pipe', type=float, default=22.0, help='파이프 바깥지름 (mm)')
    ap.add_argument('--pipe-wall', type=float, default=3.0, help='파이프 두께 (mm)')
    ap.add_argument('--wall', type=float, default=4.0, help='피팅 소켓 두께 (mm)')
    ap.add_argument('--socket', type=float, default=12.0, help='소켓 깊이 (mm)')
    ap.add_argument('--fit', type=float, default=0.25, help='소켓 반지름 여유 (mm). 헐거우면 줄이고 빡빡하면 늘릴 것')
    ap.add_argument('--flange', type=float, default=5.0, help='바닥 플랜지 두께 (mm)')
    ap.add_argument('--lip-h', type=float, default=10.0, help='앞 턱이 판 바닥보다 높은 정도 (mm)')
    ap.add_argument('--lip-t', type=float, default=5.0, help='앞 턱 두께 (mm)')
    ap.add_argument('--lip-w', type=float, default=30.0, help='앞 턱 폭 (mm)')
    ap.add_argument('--snap', type=float, default=19.0, help='클립 아래 열린 폭 (mm). 파이프 지름보다 작아야 딸깍 끼워짐')
    ap.add_argument('--min-visible', type=float, default=8.0, help='피팅 사이에 보여야 하는 파이프 최소 길이 (mm)')
    ap.add_argument('--bays', type=int, default=3, help='칸 수 (프레임은 칸+1 개)')
    ap.add_argument('-o', '--out', default='chair_stand')
    a = ap.parse_args()

    S = Stand(a)
    os.makedirs(a.out, exist_ok=True)
    for f in os.listdir(a.out):
        if f.endswith('.stl') or f in ('parts.txt', 'chair_stand_stl.zip'):
            os.remove(os.path.join(a.out, f))

    # 피팅: 출구 + 돌기 방향이 같으면 같은 부품
    # z 축으로 90도씩 돌려서 출구가 같아지는 피팅은 같은 부품. 볼트 돌기는 그 부품이 들어가는 모든 자리에서
    # 괜찮은 방향 하나로 맞춘다.
    ROTZ = {'+x': '+y', '+y': '-x', '-x': '-y', '-y': '+x', '+z': '+z', '-z': '-z'}
    INV = {v: k for k, v in ROTZ.items()}

    def rot(d, k, table):
        for _ in range(k):
            d = table[d]
        return d

    groups = defaultdict(list)
    for n in S.nodes:
        cands = [(tuple(sorted(rot(o, k, ROTZ) for o in S.nodes[n])), k) for k in range(4)]
        canon, k = min(cands)
        groups[(canon, n in S.feet, n in S.caps)].append((n, k))

    def where(n):
        x, y, z = n
        side = '바깥' if abs(abs(x) - S.xs[-1]) < 1e-6 else '안쪽'
        if n in S.caps:
            return f'{side} 옆 막이 기둥 위'
        col = '앞다리' if abs(y - S.y_front) < 1e-6 else ('뒷다리' if abs(y - S.y_post) < 1e-6 else '좌판 옆대 가운데')
        lvl = '바닥' if n in S.feet else ('좌판' if abs(z - S.z_seat) < 1e-6 else '등받이 맨 위')
        return f'{side} 프레임 {col} {lvl}'

    KIND = {'foot': '바닥 플랜지', 'cap': '캡', 'elbow': 'ㄱ자 엘보', 'tee': 'T자 티', 'cross': '4구 크로스', '5way': '5구'}
    asm_fit, asm_pipe = [], []
    plist = []
    labels = []
    letters = 'ABCDEFGHIJKLMNOP'
    for i, (key, ns) in enumerate(sorted(groups.items(), key=lambda kv: (-len(kv[1]), kv[0]))):
        canon = key[0]
        boss = {}
        for c in canon:
            boss[c] = None
            for p in ['-y', '-z', '+x', '-x', '+y']:
                if all(S.boss_ok(n, rot(c, k, INV), rot(p, k, INV)) for n, k in ns):
                    boss[c] = p
                    break
        n0, k0 = ns[0]
        m, kind = S.fitting(n0, {rot(c, k0, INV): (rot(p, k0, INV) if p else None) for c, p in boss.items()})
        m = m.rotate([0, 0, 90 * k0])                       # 기준 자세(canon)로 돌림
        tm = to_tm(m)
        name = f'{letters[i]}_{kind}.stl'
        out = tm.copy(); out.apply_translation(-out.bounds[0]); out.export(os.path.join(a.out, name))
        e = tm.bounds[1] - tm.bounds[0]
        if not tm.is_watertight:
            raise SystemExit(f'{name} 메시가 닫혀 있지 않음')
        spots = sorted({where(n) for n, _ in ns})
        plist.append((name, len(ns), KIND.get(kind, kind), ', '.join(spots)))
        for n, _ in ns:
            labels.append((n, letters[i], '#c0392b'))
        for n, k in ns:
            t = to_tm(m.rotate([0, 0, -90 * k])); t.apply_translation(n); asm_fit.append(t)

    lens = defaultdict(int)
    pipe_where = defaultdict(set)
    pipe_mid = []
    min_vis = 1e9
    for p, q in S.edges:
        L, s0 = S.pipe_span(p, q)
        vis = float(np.linalg.norm(np.subtract(q, p))) - 2 * S.E
        if vis < a.min_visible:
            raise SystemExit(f'{p}->{q}: 두 피팅 사이 보이는 파이프 {vis:.1f} mm (피팅끼리 겹치거나 너무 붙음). '
                             f'최소 {a.min_visible} mm. 높이/깊이 값을 바꿀 것')
        min_vis = min(min_vis, vis)
        lens[round(L, 1)] += 1
        d0 = int(np.argmax(np.abs(np.subtract(q, p))))
        pipe_where[round(L, 1)].add(['가로', '앞뒤', '세로'][d0])
        d = np.subtract(q, p) / np.linalg.norm(np.subtract(q, p))
        asm_pipe.append(to_tm(place(S.pipe(L).translate([0, 0, s0]), frame_to(d), p)))
        pipe_mid.append(((np.add(p, q) / 2), round(L, 1)))
    for j, (L, n) in enumerate(sorted(lens.items(), key=lambda kv: -kv[0])):
        name = f'P{j + 1}_pipe_{L:.0f}mm.stl'
        to_tm(S.pipe(L)).export(os.path.join(a.out, name))
        plist.append((name, n, f'파이프 Ø{a.pipe:.0f} x {L:.1f}', '/'.join(sorted(pipe_where[L])) + ' 방향'))
        labels += [(m, f'P{j + 1}', '#1f4e79') for m, LL in pipe_mid if LL == L]
        if L > BED:
            raise SystemExit(f'{name} 가 베드보다 김. --bays 를 늘릴 것')

    # 앞 턱 클립: 칸마다 2 개, 좌판 앞 가로 파이프 위
    clip = S.lip_clip()
    tm = to_tm(clip); tm.export(os.path.join(a.out, 'T_lip_clip.stl'))
    plist.append(('T_lip_clip.stl', 2 * a.bays, '앞 턱 클립', '좌판 앞 가로 파이프 (칸마다 2 개)'))
    with open(os.path.join(a.out, 'print_list.txt'), 'w') as f:
        f.write('파일 | 개수 | 종류 | 들어가는 자리\n')
        for row in plist:
            f.write(' | '.join(str(x) for x in row) + '\n')
        f.write(f'합계 {sum(r[1] for r in plist)} 개\n')
    for row in plist:
        print(f'{row[0]:24s} x{row[1]:<3d} {row[2]:16s} {row[3]}')
    R = np.array([[0, 0, 1.0], [1, 0, 0], [0, 1, 0]])               # 로컬 x,y,z -> 월드 y,z,x
    asm_clip = []
    for i in range(a.bays):
        x0, x1 = S.xs[i], S.xs[i + 1]
        for f in (0.3, 0.7):
            xc = x0 + (x1 - x0) * f - a.lip_w / 2
            asm_clip.append(to_tm(place(clip, R, (xc, S.y_front, S.z_seat))))
    stand_c = trimesh.util.concatenate(asm_clip)

    stand_f, stand_p = trimesh.util.concatenate(asm_fit), trimesh.util.concatenate(asm_pipe)
    allm = trimesh.util.concatenate([stand_f, stand_p, stand_c])
    allm.export(os.path.join(a.out, 'assembly.stl'))

    # 판과 겹침 / 얹히는 높이 / 유격 확인 (꼭짓점 기준)
    v = allm.vertices
    under = (np.abs(v[:, 0]) < a.length / 2) & (v[:, 1] > 0) & (v[:, 1] < a.depth)
    top = v[under, 2].max()
    behind = (np.abs(v[:, 0]) < a.length / 2) & (v[:, 2] > a.seat + 1) & (v[:, 1] > 0)
    gap_back = v[behind, 1].min() - a.depth
    ends = (v[:, 1] > 0) & (v[:, 1] < a.depth) & (v[:, 2] > a.seat + 1)
    gap_end = np.abs(v[ends, 0]).min() - a.length / 2
    cv = stand_c.vertices
    gap_front = -cv[cv[:, 2] > a.seat, 1].max()
    print(f'앞 턱: 판 앞 모서리와 유격 {gap_front:.2f} mm, 판 바닥보다 {cv[:, 2].max() - a.seat:.1f} mm 높음')
    print(f'판 아래 받침 최고점 z={top:.2f} (판 바닥 {a.seat:.0f}), 벽 뒤 유격 {gap_back:.2f}, 양 끝 유격 {gap_end:.2f} mm')

    plate = plate_mesh(a)
    for tag, el, az in (('front', 20, -65), ('side', 4, 0)):
        render([(stand_p, '#2b2b2b', 1.0), (stand_f, '#6f8394', 1.0), (stand_c, '#e8590c', 1.0), (plate, '#d08a3a', 0.5)],
               os.path.join(a.out, f'preview_{tag}.png'), el, az)
    # 조립 안내 그림: 왼쪽 두 프레임과 첫 칸에 부품 이름표
    x_lim = S.xs[1] + 1
    lab = [(p, t, c) for p, t, c in labels if p[0] <= x_lim]
    lab += [((S.xs[0] + (S.xs[1] - S.xs[0]) * 0.3, S.y_front - 20, a.seat + 5), 'T', '#a63f06')]
    render([(stand_p, '#2b2b2b', 1.0), (stand_f, '#6f8394', 1.0), (stand_c, '#e8590c', 1.0)],
           os.path.join(a.out, 'assembly_guide.png'), 22, -60, zoom=0.42, size=(10, 8), labels=lab,
           center=((S.xs[0] + S.xs[1]) / 2, S.y_post / 2, 110))
    corner = np.array([S.xs[0] + 50, S.y_front, S.z_seat])
    sel = lambda tm: np.any(np.all(np.abs(tm.vertices - corner) < 60, axis=1))  # noqa: E731
    render([(trimesh.util.concatenate([t for t in asm_pipe if sel(t)]), '#2b2b2b', 1.0),
            (trimesh.util.concatenate([t for t in asm_fit if sel(t)]), '#6f8394', 1.0),
            (trimesh.util.concatenate(asm_clip[:1]), '#e8590c', 1.0)],
           os.path.join(a.out, 'preview_joint.png'), 25, -55, zoom=0.75, size=(6, 6))
    e = allm.bounds[1] - allm.bounds[0]
    print(f'파이프: 소켓에 양쪽 {S.sock - 0.5:.1f} mm 씩 들어감, 피팅 사이에 보이는 길이 최소 {min_vis:.1f} mm')
    print(f'조립 크기 {e[0]:.0f} x {e[1]:.0f} x {e[2]:.0f} mm')


if __name__ == '__main__':
    main()
