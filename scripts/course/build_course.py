"""RoSpider 장애물 코스 파일 만들기.

    python3 scripts/course/build_course.py

출력 (cad/course/):
  실물 확인용 (3MF, 부품마다 객체/색 따로. 출력용 아님 — 출력은 각 make_*_stl.py 조각 파일로)
    bump_full.3mf      과속방지턱 조립 (조각 7 + 나비 키 12, 바스켓 무늬 1.0mm 간격)
    pipes_full.stl     금속 파이프 지름 48.6 x 1000 두 개, 사이 100
    pit_full.3mf       구덩이 1100 x 500 x 50 (요철은 보기용으로 2mm 간격)
    stairs_full.3mf    계단 600 x 1100 x 240 (MDF 받침 30/90/150/210 + 그레이팅 블록 30 x 4)
    course_full.3mf    전체 코스: 바닥(아이소핑크 50 + 구덩이 자리 비움) 위에 장애물 배치
  시뮬레이션용 (무늬 없음)
    course_eval.stl    평가용 실물 코스 지형 윗면 (단위 m, z=0 이 올린 바닥 윗면)
    course_eval_heightmap.npz  같은 높이맵 (z, xs, ys), 5mm 격자
    course_layout.png  코스 단면 + 위에서 본 그림
    training_grid.png  학습용 난이도 격자 미리보기

좌표: x=진행 방향(출발선 0), y=가로(코스 가운데 0), z=위. 3MF 는 mm, 시뮬 STL 은 m.
필요: numpy, manifold3d, matplotlib
"""
import re
import sys
import zipfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "scripts"))
import terrains as T                         # noqa: E402
import make_bump_stl as B                    # noqa: E402
import make_pit_stl as P                     # noqa: E402

FLOOR_H = 50.0          # 아이소핑크로 올린 바닥 (mm). 장애물은 이 위에 놓임, 구덩이는 이 안에 묻힘
COLORS = {
    "yellow": "#F2C230FF", "black": "#2A2A2AFF", "red": "#D03030FF", "steel": "#9AA3ADFF",
    "pit": "#B9B9B9FF", "print": "#3FA055FF", "mdf": "#C9A46EFF", "floor": "#F4A6C0FF",
}


# ---------------- 메시 도구 ----------------
def cube(sx, sy, sz, x=0.0, y=0.0, z=0.0):
    V = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], float)
    V = V * [sx, sy, sz] + [x, y, z]
    F = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
                  [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]])
    return V, F


def cylinder_y(d, length, x, y0, z0, seg=72):
    """y 방향으로 누운 원통. 바닥 접점 z0, 중심 x."""
    import manifold3d as m3
    m = m3.Manifold.cylinder(length, d / 2, d / 2, seg)                  # z 축 원통
    m = m.rotate((-90, 0, 0)).translate((x, y0, z0 + d / 2))             # z -> y
    mm = m.to_mesh()
    return np.asarray(mm.vert_properties)[:, :3].astype(float), np.asarray(mm.tri_verts)


def transform(V, F, rot180=False, dx=0.0, dy=0.0, dz=0.0):
    V = V.copy()
    if rot180:
        V[:, 0], V[:, 1] = -V[:, 0], -V[:, 1]
    return V + [dx, dy, dz], F


def merge(parts):
    Vs, Fs, off = [], [], 0
    for V, F in parts:
        Vs.append(V)
        Fs.append(F + off)
        off += len(V)
    return np.concatenate(Vs), np.concatenate(Fs)


def write_3mf(path, objects):
    """objects: [(이름, V, F, 색 이름)]."""
    names = list(COLORS)
    res = ['<basematerials id="1">' + "".join(f'<base name="{n}" displaycolor="{COLORS[n]}"/>' for n in names)
           + "</basematerials>"]
    items = []
    for i, (name, V, F, color) in enumerate(objects):
        oid = i + 2
        v = "".join(f'<vertex x="{x:.3f}" y="{y:.3f}" z="{z:.3f}"/>' for x, y, z in V.tolist())
        t = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in F.tolist())
        res.append(f'<object id="{oid}" name="{name}" type="model" pid="1" pindex="{names.index(color)}">'
                   f"<mesh><vertices>{v}</vertices><triangles>{t}</triangles></mesh></object>")
        items.append(f'<item objectid="{oid}"/>')
    model = ('<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" '
             'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
             f'<resources>{"".join(res)}</resources><build>{"".join(items)}</build></model>')
    types = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
             '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
             '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
            '</Relationships>')
    path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", types)
        z.writestr("_rels/.rels", rels)
        z.writestr("3D/3dmodel.model", model)


def read_bambu_3mf(path):
    """Bambu Studio 3MF (component + build item 변환) -> 월드 좌표 (V, F)."""
    z = zipfile.ZipFile(path)
    main = z.read("3D/3dmodel.model").decode()
    comp = re.search(r'<component p:path="([^"]+)"[^>]*transform="([^"]+)"', main)
    item = re.search(r'<item [^>]*transform="([^"]+)"', main)
    s = z.read(comp.group(1).lstrip("/")).decode()
    V = np.array(re.findall(r'<vertex x="([^"]+)" y="([^"]+)" z="([^"]+)"', s), float)
    F = np.array(re.findall(r'<triangle v1="(\d+)" v2="(\d+)" v3="(\d+)"', s), int)
    for tr in (comp.group(2), item.group(1)):
        M = np.array(tr.split(), float).reshape(4, 3)
        V = V @ M[:3] + M[3]
    return V, F


# ---------------- 장애물별 전체 (mm, 각자 원점: 진행 시작 x=0, 가로 가운데 y=0, 바닥 z=0) ----------------
def bump_full():
    a = B.parse_args(["--res", "1.0"])
    L = a.length
    mid, end = B.piece_vf(a, "mid", 0.0, L), B.piece_vf(a, "end", 0.0, L)
    kv, kf = B.key_vf(a)
    total = 2 * a.end_w + a.n_mid * a.mid_w
    y0 = -total / 2
    objs = [("bump_end_1", *transform(*end, dy=y0), "black")]
    y = y0 + a.end_w
    joints = [y]
    for k in range(a.n_mid):
        objs.append((f"bump_mid_{k + 1}", *transform(*mid, dy=y), "yellow" if k % 2 == 0 else "black"))
        y += a.mid_w
        joints.append(y)
    objs.append(("bump_end_2", *transform(*end, rot180=True, dx=L, dy=y + a.end_w), "yellow" if a.n_mid % 2 else "black"))
    for j, yj in enumerate(joints):
        for i, xc in enumerate(B.key_centers(a)):
            objs.append((f"bump_key_{j + 1}_{i + 1}", *transform(kv, kf, dx=xc, dy=yj), "red"))
    return objs


def pipes_full():
    d, L, gap = T.PIPE_D * 1000, T.PIPE_LEN * 1000, T.PIPE_GAP * 1000
    return [(f"pipe_{i + 1}", *cylinder_y(d, L, d / 2 + i * (d + gap), -L / 2, 0.0), "steel") for i in range(2)]


def pit_full(fuzz_dist=2.0):
    a = P.parse_args(["--fuzz_dist", str(fuzz_dist)])
    xs = P.grid(0.0, a.length, fuzz_dist, extra=(a.lip, a.lip + a.ramp, a.length - a.lip - a.ramp, a.length - a.lip))
    ys = P.grid(0.0, a.width, fuzz_dist)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    Z = P.profile(X, a)
    rng = np.random.default_rng(a.seed)
    Z = np.minimum(Z + rng.uniform(-a.fuzz, a.fuzz, Z.shape) * (Z < a.height - 1e-6), a.height)
    V, F = P.heightfield_solid(xs, ys, Z)
    return [("pit", *transform(V, F, dy=-a.width / 2), "pit")]


def stairs_full():
    """계단 4단: MDF 받침(디딤판 윗면 30/90/150/210, 단순 상자로 표시) 위에
    make_stair_block_stl.py 그레이팅 블록(150 x 1100 x 30) 4개."""
    import make_stair_block_stl as SB
    a = SB.parse_args([])
    V, F, _ = SB.block(a, a.width)
    V = V - [0.0, a.width / 2, 0.0]
    rise = 60.0
    objs = []
    for k in range(4):
        base = rise * (k + 1) - a.height
        objs.append((f"stair_grating_{k + 1}", *transform(V, F, dx=a.tread * k, dz=base), "print"))
    for k in range(4):   # MDF 받침: 단 k 아래 (실제 구조는 make_stair_mdf.py 격자 끼움)
        objs.append((f"mdf_support_{k + 1}", *cube(a.tread, a.width, rise * (k + 1) - a.height, a.tread * k, -a.width / 2), "mdf"))
    return objs


# ---------------- 전체 코스 ----------------
def course_full(parts):
    Lmm = {k: v * 1000 for k, v in T.COURSE_LAYOUT.items()}
    course_len = T.COURSE_LEN * 1000
    W = T.LANE_W * 1000
    objs = []
    # 바닥: 구덩이 자리만 비운 아이소핑크 50 (두 덩어리)
    p0, p1 = Lmm["pit"], Lmm["pit"] + T.PIT_LEN * 1000
    objs.append(("floor_front", *cube(p0 + 200, W, FLOOR_H, -200, -W / 2), "floor"))
    objs.append(("floor_back", *cube(course_len + 200 - p1, W, FLOOR_H, p1, -W / 2), "floor"))
    for name, V, F, c in parts["bump"]:
        objs.append((name, *transform(V, F, dx=Lmm["bump"], dz=FLOOR_H), c))
    for name, V, F, c in parts["pipes"]:
        objs.append((name, *transform(V, F, dx=Lmm["pipes"], dz=FLOOR_H), c))
    for name, V, F, c in parts["pit"]:
        objs.append((name, *transform(V, F, dx=Lmm["pit"]), c))                  # 책상 위에 바로, 윗면 = 바닥 높이
    for name, V, F, c in parts["stairs"]:
        objs.append((name, *transform(V, F, dx=Lmm["stairs"], dz=FLOOR_H), c))
    return objs


def heightfield_top_m(Z, xs, ys):
    """높이맵 (m) -> 윗면만 있는 메시 (충돌용으로 충분, 파일 절반)."""
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    V = np.stack([X, Y, Z], -1).reshape(-1, 3)
    idx = np.arange(len(V)).reshape(Z.shape)
    a, b = idx[:-1, :-1].ravel(), idx[1:, :-1].ravel()
    c, d = idx[1:, 1:].ravel(), idx[:-1, 1:].ravel()
    return V, np.concatenate([np.stack([a, b, c], 1), np.stack([a, c, d], 1)])


def main():
    out = REPO / "cad" / "course"
    out.mkdir(parents=True, exist_ok=True)
    print("장애물 메시 생성 중...")
    parts = {"bump": bump_full(), "pipes": pipes_full(), "pit": pit_full(), "stairs": stairs_full()}

    write_3mf(out / "bump_full.3mf", parts["bump"])
    P.write_stl(out / "pipes_full.stl", *merge([(V, F) for _, V, F, _ in parts["pipes"]]))
    write_3mf(out / "pit_full.3mf", parts["pit"])
    write_3mf(out / "stairs_full.3mf", parts["stairs"])
    write_3mf(out / "course_full.3mf", course_full(parts))
    for k, v in T.COURSE_LAYOUT.items():
        print(f"  {k:7s} x = {v * 1000:7.1f} mm")
    print(f"  코스 길이 {T.COURSE_LEN * 1000:.0f} mm (계단 끝), 폭 {T.LANE_W * 1000:.0f}")

    # 시뮬 평가 코스 (m)
    Z, xs, ys = T.real_course(hs=0.005)
    P.write_stl(out / "course_eval.stl", *heightfield_top_m(Z, xs, ys))
    np.savez_compressed(out / "course_eval_heightmap.npz", z=Z, xs=xs, ys=ys)
    print(f"course_eval.stl: {Z.shape}, 높이 {Z.min():.3f} ~ {Z.max():.3f} m")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LightSource

    # 코스 그림
    fig, axs = plt.subplots(2, 1, figsize=(16, 7), gridspec_kw={"height_ratios": [1, 1.4]})
    s = np.linspace(-0.2, T.COURSE_LEN + 0.2, 4000)
    axs[0].fill_between(s, -0.06, T.real_course_section(s), color="#ccc")
    axs[0].plot(s, T.real_course_section(s), "k", lw=0.8)
    for k, v in T.COURSE_LAYOUT.items():
        if k != "start":
            axs[0].annotate(k, (v, 0.27), fontsize=9)
    axs[0].set_aspect("equal")
    axs[0].set_ylim(-0.07, 0.3)
    axs[0].set_title("side section (m), floor raised 50 mm = 0, pit buried")
    axs[0].grid(alpha=0.3)
    ext = [xs[0], xs[-1], ys[0], ys[-1]]
    axs[1].imshow(LightSource(315, 35).shade(Z.T, cmap=plt.cm.terrain, vert_exag=5, blend_mode="soft"),
                  origin="lower", extent=ext)
    axs[1].set_title("top view (m)")
    plt.savefig(out / "course_layout.png", dpi=80, bbox_inches="tight")
    plt.close(fig)

    # 학습 격자
    G, types = T.training_grid(rows=6, hs=0.01)
    fig, ax = plt.subplots(figsize=(11, 12))
    ax.imshow(LightSource(315, 35).shade(G, cmap=plt.cm.terrain, vert_exag=4, blend_mode="soft"),
              origin="upper", extent=[0, 3.0 * len(types), 3.0 * 6, 0])
    for i, t in enumerate(types):
        ax.text(1.5 + 3 * i, -0.2, t, ha="center", fontsize=11)
    for r in range(6):
        ax.text(-0.2, 1.5 + 3 * r, f"diff {r / 5:.1f}", ha="right", va="center", fontsize=9)
    ax.set_title("training grid preview: columns = obstacle type, rows = difficulty (tile 3 x 3 m)", pad=24)
    ax.set_xticks([])
    ax.set_yticks([])
    plt.savefig(out / "training_grid.png", dpi=70, bbox_inches="tight")
    plt.close(fig)
    print("완료:", ", ".join(sorted(p.name for p in out.iterdir())))


if __name__ == "__main__":
    main()
