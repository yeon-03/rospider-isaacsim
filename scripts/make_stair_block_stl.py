"""계단 한 단 블록 (3D 프린팅) STL 생성. 그레이팅 계단 모양.

블록 150(진행) x 1100(가로) x 30(높이) 4개를 MDF 받침(디딤판 윗면 30/90/150/210) 위에 올려 계단 4단 (꼭대기 60/120/180/240).
예전 stairs_print.3mf 는 그레이팅을 진행 방향으로만 1/5 줄여 살 1mm / 깊이 30mm 였음 -> 약하고 발이 낄 수 있어 새로 만듦.

모양 (그레이팅): 앞 모서리(nose) 꽉 채움 + 나머지는 살(bar) 격자 사이로 구멍이 depth 깊이까지 뚫림.
  depth >= height 이면 구멍이 위아래로 뚫림 (기본. 구멍 바닥 = 아래 MDF 디딤판).
  depth < height 이면 구멍 바닥에 얇은 판(floor_t)이 있고, 그 아래는 살만 바닥까지 내려감 (속이 빈 칸).
  -> 위에서 보면 깊은 그레이팅, 출력은 세로 벽 + 짧은 브리지(구멍 폭)라 서포트 없이 됨, 재료도 적음
  살 방향: 진행 방향 사이 살 bar_x (실제 그레이팅의 베어링 바), 가로 방향 사이 살 bar_y (크로스 바)
가로 1100 은 베드에 안 들어가서 piece_w 폭 조각으로 나눔. 조각마다 홈 배치가 같아서 STL 하나를 여러 번 출력.
  조각 경계 살 = bar (조각 양끝에 bar/2 씩)

    python3 scripts/make_stair_block_stl.py
    python3 scripts/make_stair_block_stl.py --depth 8 --bar 4 --open_len 80

출력 cad/stair/: stair_block_piece.stl (출력용), stair_block_full.stl (확인용, 블록 1개), stair_block_preview.png
좌표: x=진행(앞 모서리 x=0), y=가로, z=위. 단위 mm. 필요: numpy, manifold3d
"""
import argparse
import math
import struct
from pathlib import Path

import numpy as np
import manifold3d as m3


def parse_args(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--tread", type=float, default=150.0, help="진행 방향 깊이 mm")
    ap.add_argument("--width", type=float, default=1100.0, help="가로 mm")
    ap.add_argument("--height", type=float, default=30.0, help="높이 mm (아래는 MDF 받침)")
    ap.add_argument("--depth", type=float, default=30.0, help="그레이팅 구멍 깊이 mm (윗면에서 구멍 바닥판까지)")
    ap.add_argument("--floor_t", type=float, default=2.0, help="구멍 바닥판 두께 mm")
    ap.add_argument("--bar_x", type=float, default=3.0, help="진행 방향으로 늘어선 구멍 사이 살 두께 mm")
    ap.add_argument("--bar_y", type=float, default=4.0, help="가로 방향 구멍 사이 살 두께 mm (조각 경계는 반씩)")
    ap.add_argument("--nose", type=float, default=8.0, help="앞 모서리 꽉 채운 폭 mm (발이 제일 많이 닿는 곳)")
    ap.add_argument("--back", type=float, default=4.0, help="뒤쪽 벽 두께 mm")
    ap.add_argument("--open_x", type=float, default=12.5, help="구멍 진행 방향 폭 목표 mm (발끝 지름 18mm보다 작게. 12.7이면 발끝이 약 2.6mm만 들어감)")
    ap.add_argument("--open_len", type=float, default=70.0, help="구멍 가로 길이 목표 mm (조각에 맞게 조정됨)")
    ap.add_argument("--piece_w", type=float, default=220.0, help="조각 가로 mm (width 를 나눠떨어지게)")
    ap.add_argument("--out", default="cad/stair")
    return ap.parse_args(argv)


def openings(a):
    """조각 하나 안의 구멍 사각형 [(x0, x1, y0, y1)]. 조각 좌표 (y 0~piece_w)."""
    span = a.tread - a.nose - a.back
    n_x = max(1, round((span + a.bar_x) / (a.open_x + a.bar_x)))
    ox = (span - (n_x - 1) * a.bar_x) / n_x
    n_y = max(1, round(a.piece_w / (a.open_len + a.bar_y)))
    oy = (a.piece_w - n_y * a.bar_y) / n_y               # 양끝 bar_y/2 + 사이 bar_y
    rects = []
    for i in range(n_x):
        x0 = a.nose + i * (ox + a.bar_x)
        for j in range(n_y):
            y0 = a.bar_y / 2 + j * (oy + a.bar_y)
            rects.append((x0, x0 + ox, y0, y0 + oy))
    return rects, ox, oy, n_y


def block(a, width):
    """폭 width (piece_w 의 배수) 블록 메시. 구멍(위) + 바닥판 + 빈 칸(아래)."""
    n = round(width / a.piece_w)
    body = m3.Manifold.cube((a.tread, width, a.height))
    rects, *_ = openings(a)
    through = a.depth >= a.height                        # 위아래로 뚫린 그레이팅
    z_floor = -1.0 if through else a.height - a.depth    # 구멍 바닥판 윗면
    cuts = []
    for k in range(n):
        for x0, x1, y0, y1 in rects:
            top = m3.Manifold.cube((x1 - x0, y1 - y0, a.height - z_floor + 1.0)).translate((x0, y0 + k * a.piece_w, z_floor))
            cuts.append(top)
            if not through:
                low = m3.Manifold.cube((x1 - x0, y1 - y0, z_floor - a.floor_t + 1.0)).translate((x0, y0 + k * a.piece_w, -1.0))
                cuts.append(low)
    body = body - m3.Manifold.batch_boolean(cuts, m3.OpType.Add)
    mm = body.to_mesh()
    return np.asarray(mm.vert_properties)[:, :3].astype(float), np.asarray(mm.tri_verts), body


def write_stl(path, V, F):
    path.parent.mkdir(parents=True, exist_ok=True)
    P = V[F].astype(np.float32)
    n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    rec = np.zeros(len(F), dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    rec["n"], rec["v"] = n, P.reshape(-1, 9)
    with open(path, "wb") as f:
        f.write(path.name.encode()[:80].ljust(80, b" "))
        f.write(struct.pack("<I", len(F)))
        f.write(rec.tobytes())


def main(argv=None):
    a = parse_args(argv)
    n = a.width / a.piece_w
    if abs(n - round(n)) > 1e-6:
        raise SystemExit(f"width {a.width} 가 piece_w {a.piece_w} 로 나눠떨어지지 않음")
    rects, ox, oy, n_y = openings(a)
    out = Path(a.out)
    V, F, piece = block(a, a.piece_w)
    write_stl(out / "stair_block_piece.stl", V, F)
    Vf, Ff, full = block(a, a.width)
    write_stl(out / "stair_block_full.stl", Vf, Ff)
    print(f"블록 {a.tread:.0f} x {a.width:.0f} x {a.height:.0f}, 구멍 {ox:.1f} x {oy:.1f} 깊이 {a.depth}, "
          f"살 {a.bar_x}/{a.bar_y}, 앞 모서리 {a.nose}, " + ("위아래 관통" if a.depth >= a.height else f"바닥판 {a.floor_t}"))
    print(f"stair_block_piece.stl: {a.tread:.0f} x {a.piece_w:.0f} x {a.height:.0f}, 홈 {len(rects)}개, "
          f"블록 1개당 {round(n)}조각, 계단 4단이면 {4 * round(n)}조각")
    print(f"검사: 조각 {piece.status()}, 덩어리 {len(piece.decompose())}, 부피 {piece.volume() / 1000:.0f} cm3 / "
          f"전체 {full.status()}, 부피 {full.volume() / 1000:.0f} cm3")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(1, 2, figsize=(15, 4), gridspec_kw={"width_ratios": [3.2, 1]})
        ax = axs[0]
        ax.add_patch(plt.Rectangle((0, 0), a.width, a.tread, fc="#3fa055", ec="k"))
        for k in range(round(n)):
            for x0, x1, y0, y1 in rects:
                ax.add_patch(plt.Rectangle((y0 + k * a.piece_w, x0), y1 - y0, x1 - x0, fc="#23663a", ec="none"))
            if k:
                ax.axvline(k * a.piece_w, color="r", lw=0.8, ls="--")
        ax.set_xlim(-10, a.width + 10)
        ax.set_ylim(-10, a.tread + 10)
        ax.set_aspect("equal")
        ax.set_xlabel("width (mm), red = piece seams")
        ax.set_ylabel("travel (mm), nose at 0")
        ax.set_title(f"grating stair block top: holes {ox:.1f} x {oy:.0f}, depth {a.depth}, bars {a.bar_x}/{a.bar_y}, nose {a.nose}")
        ax = axs[1]
        ax.add_patch(plt.Rectangle((0, 0), a.tread, a.height, fc="#3fa055", ec="k"))
        zf = max(0.0, a.height - a.depth)
        n_x = len({r[0] for r in rects})
        for i in range(n_x):
            x0 = a.nose + i * (ox + a.bar_x)
            ax.add_patch(plt.Rectangle((x0, zf), ox, a.depth, fc="white", ec="k", lw=0.5))
            if zf > 0:
                ax.add_patch(plt.Rectangle((x0, 0), ox, zf - a.floor_t, fc="#dddddd", ec="k", lw=0.3))
        ax.set_xlim(-5, a.tread + 5)
        ax.set_ylim(-5, a.height + 5)
        ax.set_aspect("equal")
        ax.set_title("side section (white = hole, grey = hollow below)")
        plt.savefig(out / "stair_block_preview.png", dpi=80, bbox_inches="tight")
    except ImportError:
        pass


if __name__ == "__main__":
    main()
