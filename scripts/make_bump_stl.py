"""과속방지턱 3D 프린팅용 STL 생성 (조립식 고무 과속방지턱 도면 축소판).

도면(1000 과속방지턱)을 참고한 형태:
  - 단면(진행 방향): 사다리꼴. 가운데 평평한 윗면 + 양쪽 경사면. 도면 비율(전체 1000 중 윗면 300) 유지
  - 가로 방향: 가운데 조각(같은 것 여러 개) + 양끝 날개 조각(평면에서 바깥 모서리가 둥글고,
    바깥쪽으로 갈수록 낮아짐. 실제 제품 사진 참고)
  - 윗면은 45도 바스켓 무늬 홈(--groove, 0이면 매끈). 볼트 구멍, 바닥 홈은 뺐다
  - bump_assembly.3mf 는 조각 7개를 조립 위치에 놓은 확인용 (무늬 포함, 조각마다 따로 색 지정 가능)

기본값: 진행 방향 400, 가로 전체 1100, 높이 80 (mm)
        = 끝 조각 100 x 2 + 가운데 조각 180 x 5

    python3 scripts/make_bump_stl.py
    python3 scripts/make_bump_stl.py --mid_w 225 --n_mid 4      # 끝 100 x2 + 225 x4

출력 (cad/bump/):
  bump_mid.stl          가운데 조각 (n_mid 개 출력)
  bump_end.stl          끝 조각 (2개 출력, 반대쪽 끝은 180도 돌려서 놓으면 됨)
  bump_assembly.3mf     조립 확인용 (출력용 아님). 조각 7개가 각각 객체, 노랑/검정 번갈아 색 지정.
                        파일 크기 때문에 무늬 메시 간격은 --asm_res (기본 1.0mm)
  bump_assembly.stl     조립 확인용, 무늬 없는 단순 버전
  half/                 진행 방향 400이 베드에 안 들어갈 때 쓰는 반쪽 조각
    bump_mid_half.stl         가운데 반쪽 (가운데 조각 1개당 2개, 하나는 180도 돌려서 맞댐)
    bump_end_half.stl         끝 반쪽
    bump_end_half_mirror.stl  끝 반쪽 거울상 (끝 조각 1개 = half + mirror)

좌표: x=진행 방향, y=가로, z=위. 단위 mm. 바닥 z=0. 외부 패키지 없이 바이너리 STL 을 직접 쓴다.
"""
import argparse
import math
import struct
import zipfile

import numpy as np
from pathlib import Path


# ---------------- 형상 ----------------
def profile(x, a):
    """진행 방향 단면 높이. 양 끝 edge 두께에서 경사로 올라가 가운데 top 폭만큼 평평."""
    L, h, top, e = a.length, a.height, a.top, a.edge
    ramp = (L - top) / 2.0
    d = min(x, L - x)                      # 가까운 끝에서 거리
    if d >= ramp:
        return h
    return e + (h - e) * max(0.0, d) / ramp


def corner_inset(x, a):
    """끝 조각 바깥쪽 모서리(평면) 둥글리기. 바깥 면이 x 위치에서 안쪽으로 들어간 양(mm)."""
    rx, ry = a.corner_x, a.corner_y
    d = min(x, a.length - x)
    if d >= rx:
        return 0.0
    t = (rx - d) / rx                      # 0(모서리 끝) ~ 1(맨 끝)
    return ry * (1.0 - math.sqrt(max(0.0, 1.0 - t * t)))


def weave_depth(x, y, a):
    """바스켓 무늬 홈 깊이(0~groove). 45도 돌린 정사각 칸을 체크무늬로 나누고,
    칸마다 줄무늬(ribs 개) 방향을 번갈아 바꿈. 칸 경계에도 홈."""
    if a.groove <= 0:
        return 0.0
    u = (x + y) / math.sqrt(2.0)
    v = (x - y) / math.sqrt(2.0)
    C = a.cell
    fu, fv = u / C - math.floor(u / C), v / C - math.floor(v / C)
    if min(fu, 1 - fu, fv, 1 - fv) * C < a.line / 2:      # 칸 경계 홈
        return a.groove
    w = fv if (math.floor(u / C) + math.floor(v / C)) % 2 == 0 else fu
    r = w * a.ribs - math.floor(w * a.ribs)               # 줄 하나 안에서 위치 0~1
    if r < 1e-9 or r > 1 - 1e-9:
        return a.groove
    # 줄 경계에 홈: 가운데는 솟은 면, 경계 근처 line/2 는 홈, 그 사이는 45도 경사
    d = min(r, 1 - r) * C / a.ribs                         # 줄 경계에서 거리(mm)
    half = a.line / 2
    if d <= half:
        return a.groove
    if d >= half + a.groove:
        return 0.0
    return a.groove - (d - half)


def textured(zfun, a):
    """윗면 높이에서 홈을 판다. 얇은 가장자리 근처는 무늬를 줄여서 뚫리지 않게."""
    def f(x, y):
        z = zfun(x, y)
        fade = min(1.0, max(0.0, (z - a.edge - 1.0) / 6.0))
        return z - weave_depth(x, y, a) * fade
    return f


# ---------------- 메시 ----------------
def normal(p, q, r):
    ux, uy, uz = q[0] - p[0], q[1] - p[1], q[2] - p[2]
    vx, vy, vz = r[0] - p[0], r[1] - p[1], r[2] - p[2]
    nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
    n = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
    return (nx / n, ny / n, nz / n)


def write_stl(path, tris):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "wb") as f:
        f.write(path.name.encode()[:80].ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for t in tris:
            f.write(struct.pack("<3f", *normal(*t)))
            for p in t:
                f.write(struct.pack("<3f", *p))
            f.write(b"\0\0")


def mesh_xml(T):
    """삼각형 목록 -> 3MF <mesh> 문자열 (꼭짓점 중복 제거, 면적 0 삼각형 제외)."""
    idx, verts, tris = {}, [], []
    for t in T:
        ids = []
        for p in t:
            k = (round(p[0], 4), round(p[1], 4), round(p[2], 4))
            if k not in idx:
                idx[k] = len(verts)
                verts.append(k)
            ids.append(idx[k])
        if len(set(ids)) == 3:
            tris.append(ids)
    v = "".join(f'<vertex x="{x:g}" y="{y:g}" z="{z:g}"/>' for x, y, z in verts)
    f = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in tris)
    return f"<mesh><vertices>{v}</vertices><triangles>{f}</triangles></mesh>"


def write_3mf(path, objects):
    """objects: [(이름, mesh_xml, 색 인덱스, (dx, dy, 180도 회전 여부))]. 색 0=노랑, 1=검정, 2=빨강."""
    res = ['<basematerials id="1"><base name="yellow" displaycolor="#F2C230FF"/>'
           '<base name="black" displaycolor="#2A2A2AFF"/>'
           '<base name="red" displaycolor="#D03030FF"/></basematerials>']
    items = []
    for i, (name, mx, color, (dx, dy, rot)) in enumerate(objects):
        oid = i + 2
        res.append(f'<object id="{oid}" name="{name}" type="model" pid="1" pindex="{color}">{mx}</object>')
        m = f"-1 0 0 0 -1 0 0 0 1 {dx:g} {dy:g} 0" if rot else f"1 0 0 0 1 0 0 0 1 {dx:g} {dy:g} 0"
        items.append(f'<item objectid="{oid}" transform="{m}"/>')
    model = ('<?xml version="1.0" encoding="UTF-8"?>\n'
             '<model unit="millimeter" xml:lang="en-US" '
             'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
             f'<resources>{"".join(res)}</resources><build>{"".join(items)}</build></model>')
    types = ('<?xml version="1.0" encoding="UTF-8"?>\n'
             '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
             '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
             '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
             '</Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?>\n'
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Target="/3D/3dmodel.model" Id="rel0" '
            'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", types)
        z.writestr("_rels/.rels", rels)
        z.writestr("3D/3dmodel.model", model)


def solid(xs, ylo, yhi, zfun, nt=1):
    """x 마다 y 범위 [ylo(x), yhi], 윗면 높이 zfun(x, y) 인 닫힌 솔리드 (바닥 z=0).
    y 방향은 nt 칸으로 나눔 (높이가 y에 무관하면 1칸이면 충분)."""
    n = len(xs)
    Y = [[ylo[i] + (yhi - ylo[i]) * j / nt for j in range(nt + 1)] for i in range(n)]
    top = [[(xs[i], Y[i][j], zfun(xs[i], Y[i][j])) for j in range(nt + 1)] for i in range(n)]
    bot = [[(xs[i], Y[i][j], 0.0) for j in range(nt + 1)] for i in range(n)]
    T = []
    for i in range(n - 1):
        for j in range(nt):
            a, b, c, d = top[i][j], top[i + 1][j], top[i + 1][j + 1], top[i][j + 1]
            T += [(a, b, c), (a, c, d)]                    # 윗면
            a, b, c, d = bot[i][j], bot[i + 1][j], bot[i + 1][j + 1], bot[i][j + 1]
            T += [(a, c, b), (a, d, c)]                    # 바닥
        # ylo 쪽 옆면(j=0), yhi 쪽 옆면(j=nt)
        A, B, a_, b_ = top[i][0], top[i + 1][0], bot[i][0], bot[i + 1][0]
        T += [(a_, b_, B), (a_, B, A)]
        A, B, a_, b_ = top[i][nt], top[i + 1][nt], bot[i][nt], bot[i + 1][nt]
        T += [(a_, B, b_), (a_, A, B)]
    for j in range(nt):                                    # 앞(x 최소) / 뒤(x 최대) 끝면
        a, b, c, d = bot[0][j], bot[0][j + 1], top[0][j + 1], top[0][j]
        T += [(a, c, b), (a, d, c)]
        k = n - 1
        a, b, c, d = bot[k][j], bot[k][j + 1], top[k][j + 1], top[k][j]
        T += [(a, b, c), (a, c, d)]
    return T


def mirror_y(T, w):
    return [tuple((p[0], w - p[1], p[2]) for p in (t[0], t[2], t[1])) for t in T]


def shift(T, dx=0.0, dy=0.0):
    return [tuple((p[0] + dx, p[1] + dy, p[2]) for p in t) for t in T]


def sample_x(a, x0, x1):
    """경사가 꺾이는 점을 꼭 포함하고, 둥근 모서리 구간은 촘촘하게."""
    L, ramp = a.length, (a.length - a.top) / 2.0
    pts = {x0, x1}
    for k in range(a.seg + 1):
        for base in (0.0, L - a.corner_x):
            pts.add(base + a.corner_x * k / a.seg)
    pts |= {ramp, L - ramp}
    if a.groove > 0:                                       # 무늬용 균일 간격
        k = 0
        while k * a.res <= L:
            pts.add(k * a.res)
            k += 1
    return sorted(p for p in pts if x0 - 1e-9 <= p <= x1 + 1e-9)


def end_height(x, y, a):
    """끝 조각 윗면: 진행 방향 단면과, 바깥 면에서 안쪽으로 올라가는 경사 중 낮은 쪽 (사진처럼 끝이 비스듬히 내려감)."""
    d = y - corner_inset(x, a)                             # 바깥 면에서 안쪽으로 거리
    side = a.edge + (a.height - a.edge) * max(0.0, d) / a.end_w
    return min(profile(x, a), side)


def piece(a, kind, x0, x1):
    xs = sample_x(a, x0, x1)
    if kind == "mid":
        nt = max(1, math.ceil(a.mid_w / a.res)) if a.groove > 0 else 1
        T = solid(xs, [0.0] * len(xs), a.mid_w, textured(lambda x, y: profile(x, a), a), nt=nt)
    else:   # 끝 조각: y=0 쪽이 바깥(둥근 면), y=end_w 쪽이 가운데 조각과 맞닿는 면
        nt = max(a.seg, math.ceil(a.end_w / a.res)) if a.groove > 0 else a.seg
        T = solid(xs, [corner_inset(x, a) for x in xs], a.end_w,
                  textured(lambda x, y: end_height(x, y, a), a), nt=nt)
    return shift(T, dx=-x0)


# ---------------- 나비 키 (조각 연결) ----------------
def wing(a, xc, y0, sgn):
    """맞닿는 면 y0 에서 sgn 방향(+1/-1)으로 벌어지는 나비 날개(사다리꼴) 평면 좌표."""
    n, t, l = a.key_neck / 2, a.key_tail / 2, a.key_wing
    e = 0.05 * -sgn                                        # 면 바깥으로 살짝 내밀어 경계면 겹침 방지
    pts = [(xc - n, y0 + e), (xc + n, y0 + e), (xc + t, y0 + sgn * l), (xc - t, y0 + sgn * l)]
    return pts if sgn > 0 else pts[::-1]                   # 반시계 방향 유지


def key_centers(a):
    return [a.length / 2 - a.key_dx, a.length / 2 + a.key_dx]


def slot_cut(a, kind, x0, x1):
    """조각에 팔 홈 (바닥 z=0 에서 위로 key_h + 1). x0~x1 안에 완전히 든 홈만."""
    import manifold3d as m3
    faces = [(a.end_w, -1)] if kind == "end" else [(0.0, +1), (a.mid_w, -1)]
    cuts = None
    for xc in key_centers(a):
        if xc - a.key_tail / 2 < x0 or xc + a.key_tail / 2 > x1:
            continue
        for y0, sgn in faces:
            c = m3.Manifold.extrude(m3.CrossSection([wing(a, xc, y0, sgn)]), a.key_h + 1.0)
            c = c.translate((0.0, 0.0, -0.5))              # 바닥면 아래까지 뚫음
            cuts = c if cuts is None else cuts + c
    return cuts


def key_vf(a):
    """나비 키 한 덩어리 (틈 key_gap 만큼 줄임, 들어가는 위쪽 끝 1mm 모따기). 맞닿는 선이 y=0, 중심 x=0."""
    import manifold3d as m3
    n, t, l = a.key_neck / 2, a.key_tail / 2, a.key_wing
    bow = [(-t, -l), (t, -l), (n, 0.0), (t, l), (-t, l), (-n, 0.0)]     # 반시계, 꼭짓점 6개

    def inset(poly, d):
        """각 꼭짓점을 양옆 변의 안쪽 평행선 교점으로 옮김 (꼭짓점 수/순서 유지)."""
        P = np.array(poly, dtype=float)
        out = []
        for i in range(len(P)):
            p0, p1, p2 = P[i - 1], P[i], P[(i + 1) % len(P)]
            lines = []
            for q0, q1 in ((p0, p1), (p1, p2)):
                e = (q1 - q0) / np.linalg.norm(q1 - q0)
                nrm = np.array([-e[1], e[0]])                  # 반시계 다각형의 안쪽 법선
                lines.append((q0 + nrm * d, e))
            (o1, e1), (o2, e2) = lines
            s_ = np.linalg.solve(np.array([e1, -e2]).T, o2 - o1)[0]
            out.append(o1 + e1 * s_)
        return np.array(out)

    B = inset(bow, a.key_gap)
    T = inset(B, 1.0)
    rings = [(B, 0.0), (B, a.key_h - 1.0), (T, a.key_h)]
    V = np.array([(x, y, z) for R, z in rings for x, y in R])
    k = len(bow)
    cap = np.asarray(m3.triangulate([B.tolist()]))           # 다각형 인덱스 0..k-1
    F = [tuple(c[::-1]) for c in cap]                          # 바닥 (아래쪽)
    F += [tuple(c + 2 * k) for c in cap]                       # 윗면
    for r in range(2):                                         # 옆면 띠 2개
        for i in range(k):
            j = (i + 1) % k
            a0, a1, b0, b1 = r * k + i, r * k + j, (r + 1) * k + i, (r + 1) * k + j
            F += [(a0, a1, b1), (a0, b1, b0)]
    F = np.array(F)
    M = m3.Manifold(m3.Mesh(vert_properties=V.astype(np.float32), tri_verts=F.astype(np.uint32)))
    if M.status() != m3.Error.NoError or len(M.decompose()) != 1 or M.volume() <= 0:
        raise SystemExit(f"나비 키 메시 오류: {M.status()}")
    mm = M.to_mesh()
    return np.asarray(mm.vert_properties)[:, :3].astype(np.float64), np.asarray(mm.tri_verts)


# ---------------- 메시 변환 / 저장 (numpy) ----------------
def to_vf(T):
    arr = np.asarray(T, dtype=np.float64).reshape(-1, 3)
    V, inv = np.unique(np.round(arr, 5), axis=0, return_inverse=True)
    F = inv.reshape(-1, 3)
    F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
    return V, F


def piece_vf(a, kind, x0, x1, keys=True):
    V, F = to_vf(piece(a, kind, x0, x1))
    if not keys:
        return V, F
    import manifold3d as m3
    cuts = slot_cut(a, kind, x0, x1)
    if cuts is None:
        return V, F
    body = m3.Manifold(m3.Mesh(vert_properties=V.astype(np.float32), tri_verts=F.astype(np.uint32)))
    if body.status() != m3.Error.NoError:
        raise SystemExit(f"{kind} 메시가 닫혀 있지 않음: {body.status()}")
    body = body - cuts.translate((-x0, 0.0, 0.0))
    mm = body.to_mesh()
    return np.asarray(mm.vert_properties)[:, :3].astype(np.float64), np.asarray(mm.tri_verts)


def write_stl_vf(path, V, F):
    path.parent.mkdir(parents=True, exist_ok=True)
    P = V[F].astype(np.float32)
    nrm = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
    rec = np.zeros(len(F), dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    rec["n"], rec["v"] = nrm, P.reshape(-1, 9)
    with open(path, "wb") as f:
        f.write(path.name.encode()[:80].ljust(80, b" "))
        f.write(struct.pack("<I", len(F)))
        f.write(rec.tobytes())


def mesh_xml_vf(V, F):
    v = "".join(f'<vertex x="{x:.4g}" y="{y:.4g}" z="{z:.4g}"/>' for x, y, z in V.tolist())
    t = "".join(f'<triangle v1="{i}" v2="{j}" v3="{k}"/>' for i, j, k in F.tolist())
    return f"<mesh><vertices>{v}</vertices><triangles>{t}</triangles></mesh>"


def mirror_y_vf(V, F, w):
    V = V.copy()
    V[:, 1] = w - V[:, 1]
    return V, F[:, ::-1]


def parse_args(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--height", type=float, default=80.0, help="높이 mm")
    ap.add_argument("--length", type=float, default=400.0, help="진행 방향 길이 mm")
    ap.add_argument("--top", type=float, default=None, help="윗면 평평한 폭 mm (기본: 도면 비율 0.3 x length)")
    ap.add_argument("--edge", type=float, default=3.0, help="앞뒤 가장자리 두께 mm")
    ap.add_argument("--mid_w", type=float, default=180.0, help="가운데 조각 가로 mm")
    ap.add_argument("--n_mid", type=int, default=5, help="가운데 조각 개수")
    ap.add_argument("--end_w", type=float, default=100.0, help="끝 조각 가로 mm")
    ap.add_argument("--corner_x", type=float, default=None, help="끝 둥근 모서리 진행 방향 크기 (기본: 도면 비율 0.17 x length)")
    ap.add_argument("--corner_y", type=float, default=None, help="끝 둥근 모서리 가로 크기 (기본: end_w - 25)")
    ap.add_argument("--seg", type=int, default=24, help="둥근 모서리 분할 수")
    ap.add_argument("--groove", type=float, default=2.0, help="윗면 무늬 홈 깊이 mm (0이면 무늬 없음)")
    ap.add_argument("--cell", type=float, default=40.0, help="무늬 칸 한 변 mm (45도 돌린 정사각)")
    ap.add_argument("--ribs", type=int, default=3, help="칸 하나 안의 줄 개수")
    ap.add_argument("--line", type=float, default=1.2, help="홈 바닥 폭 mm")
    ap.add_argument("--res", type=float, default=0.6, help="무늬 메시 간격 mm (작을수록 곱지만 파일 커짐)")
    ap.add_argument("--asm_res", type=float, default=1.0, help="조립 3MF 의 무늬 메시 간격 mm (파일 크기용)")
    ap.add_argument("--no_keys", action="store_true", help="나비 키 홈을 파지 않음")
    ap.add_argument("--key_h", type=float, default=40.0, help="나비 키 높이 mm (바닥에서 위로)")
    ap.add_argument("--key_neck", type=float, default=14.0, help="나비 키 잘록한 폭 mm (맞닿는 선)")
    ap.add_argument("--key_tail", type=float, default=26.0, help="나비 키 넓은 끝 폭 mm")
    ap.add_argument("--key_wing", type=float, default=18.0, help="날개 하나 길이 mm (맞닿는 선에서 조각 안쪽으로)")
    ap.add_argument("--key_dx", type=float, default=80.0, help="키 위치: 가운데에서 앞뒤로 mm (2개)")
    ap.add_argument("--key_gap", type=float, default=0.3, help="키 틈 mm (한쪽). 빡빡하면 0.4")
    ap.add_argument("--out", default="cad/bump")
    a = ap.parse_args(argv)
    a.top = 0.3 * a.length if a.top is None else a.top
    a.corner_x = 0.17 * a.length if a.corner_x is None else a.corner_x
    a.corner_y = a.end_w - 25.0 if a.corner_y is None else a.corner_y
    return a


def main(argv=None):
    a = parse_args(argv)
    keys = not a.no_keys

    out = Path(a.out)
    L, H = a.length, a.height
    total = 2 * a.end_w + a.n_mid * a.mid_w
    ramp = (L - a.top) / 2.0
    print(f"전체 {L:.0f} x {total:.0f} x {H:.0f} mm, 경사 {math.degrees(math.atan((H - a.edge) / ramp)):.1f}도")
    print(f"끝 조각 바깥 경사 {math.degrees(math.atan((H - a.edge) / a.end_w)):.1f}도")
    if keys:
        zmin = min(profile(xc - a.key_tail / 2, a) for xc in key_centers(a)) - a.groove
        print(f"나비 키: x={key_centers(a)}, 높이 {a.key_h}, 키 위 남는 두께 최소 {zmin - a.key_h - 0.5:.1f}mm")

    write_stl_vf(out / "bump_mid.stl", *piece_vf(a, "mid", 0.0, L, keys))
    write_stl_vf(out / "bump_end.stl", *piece_vf(a, "end", 0.0, L, keys))
    print(f"bump_mid.stl  {L:.0f} x {a.mid_w:.0f}  x {a.n_mid}개")
    print(f"bump_end.stl  {L:.0f} x {a.end_w:.0f}  x 2개 (반대쪽은 180도 돌림)")
    n_keys = 2 * (a.n_mid + 1)
    if keys:
        kv, kf = key_vf(a)
        write_stl_vf(out / "bump_key.stl", kv, kf)
        print(f"bump_key.stl  나비 키 x {n_keys}개")

    # 반쪽 (진행 방향을 가운데에서 자름)
    h = L / 2.0
    write_stl_vf(out / "half" / "bump_mid_half.stl", *piece_vf(a, "mid", 0.0, h, keys))
    ev, ef = piece_vf(a, "end", 0.0, h, keys)
    write_stl_vf(out / "half" / "bump_end_half.stl", ev, ef)
    write_stl_vf(out / "half" / "bump_end_half_mirror.stl", *mirror_y_vf(ev, ef, a.end_w))
    print(f"half/  반쪽 {h:.0f} x (가운데 {a.mid_w:.0f} / 끝 {a.end_w:.0f})")

    # 조립 확인용 3MF: 끝(y=0쪽 둥근 면) + 가운데 n개 + 끝(180도 회전), 색 번갈아, 키는 빨강
    r, a.res = a.res, a.asm_res
    mx_mid = mesh_xml_vf(*piece_vf(a, "mid", 0.0, L, keys))
    mx_end = mesh_xml_vf(*piece_vf(a, "end", 0.0, L, keys))
    a.res = r
    objs = [("end_1", mx_end, 1, (0.0, 0.0, False))]
    joints = [a.end_w]
    y = a.end_w
    for k in range(a.n_mid):
        objs.append((f"mid_{k + 1}", mx_mid, k % 2, (0.0, y, False)))
        y += a.mid_w
        joints.append(y)
    objs.append(("end_2", mx_end, a.n_mid % 2, (L, y + a.end_w, True)))
    if keys:
        mx_key = mesh_xml_vf(kv, kf)
        for j, yj in enumerate(joints):
            for i, xc in enumerate(key_centers(a)):
                objs.append((f"key_{j + 1}_{i + 1}", mx_key, 2, (xc, yj, False)))
    write_3mf(out / "bump_assembly.3mf", objs)
    print(f"bump_assembly.3mf  조각 {a.n_mid + 2}개" + (f" + 키 {n_keys}개" if keys else ""))

    # 조립 확인용 STL: 무늬, 홈 없는 단순 버전
    g, a.groove = a.groove, 0.0
    mid, end = piece(a, "mid", 0.0, L), piece(a, "end", 0.0, L)
    a.groove = g
    asm = list(end)
    y = a.end_w
    for _ in range(a.n_mid):
        asm += shift(mid, dy=y)
        y += a.mid_w
    asm += [tuple((L - p[0], y + a.end_w - p[1], p[2]) for p in t) for t in end]
    write_stl(out / "bump_assembly.stl", asm)


if __name__ == "__main__":
    main()
