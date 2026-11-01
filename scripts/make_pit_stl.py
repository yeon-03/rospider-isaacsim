"""구덩이(오목한 홈통) 3D 프린팅용 STL 생성. 윗면에 fuzzy skin 같은 잔 요철을 메시로 넣는다.

모양: 1100(가로, 코스 폭) x 500(진행 방향) x 50(높이) 블록 윗면을 진행 방향으로 오목하게 판 홈통.
  - 진행 방향 단면: 양쪽 테두리(lip) 평평 -> 1/4 타원으로 내려감 -> 가운데 평평한 바닥
  - 바닥 두께 floor 만큼 남김 (구덩이 깊이 = height - floor)
  - 가로 양 끝은 열려 있음 (단면이 그대로 보임)
Bambu Studio fuzzy skin 은 벽(둘레)에만 적용돼 윗면에는 안 먹으므로, 요철을 메시 자체에 넣었다.
  요철: 간격 fuzz_dist 격자 점마다 높이를 -fuzz~+fuzz 로 무작위 (Bambu 기본 0.3mm / 0.8mm 와 같은 값)
  조각 경계 근처는 요철을 줄여 조각끼리 높이가 맞게 함

조각: 진행 방향 2개(가운데에서 자름, 같은 파일 180도 돌려 씀) x 가로 n 개(같은 파일)
      -> 출력은 pit_piece.stl 하나를 (2 x n) 번

    python3 scripts/make_pit_stl.py
    python3 scripts/make_pit_stl.py --floor 3 --ramp 150 --bed 250

좌표: x=진행 방향, y=가로, z=위. 단위 mm. 필요: numpy (검사에 manifold3d)
"""
import argparse
import math
import struct
from pathlib import Path

import numpy as np


def profile(x, a):
    """진행 방향 단면 윗면 높이 (fuzz 전)."""
    L, H = a.length, a.height
    bottom = a.floor
    d = np.minimum(x, L - x)                               # 가까운 테두리에서 거리
    t = np.clip((d - a.lip) / a.ramp, 0.0, 1.0)            # 0: 테두리 끝, 1: 바닥 시작
    # 1/4 타원: 테두리에서 거의 수직으로 떨어지고 바닥에서 수평으로 이어짐
    drop = (H - bottom) * np.sqrt(np.clip(1.0 - (1.0 - t) ** 2, 0.0, 1.0))
    z = H - drop
    return np.where(d <= a.lip, H, z)


def heightfield_solid(xs, ys, Z):
    """격자 윗면 Z[i, j] (x=xs[i], y=ys[j]) + 평평한 바닥 z=0 인 닫힌 솔리드. (V, F) 반환."""
    nx, ny = len(xs), len(ys)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    top = np.stack([X, Y, Z], -1).reshape(-1, 3)
    bot = np.stack([X, Y, np.zeros_like(Z)], -1).reshape(-1, 3)
    V = np.concatenate([top, bot])
    off = nx * ny
    idx = np.arange(nx * ny).reshape(nx, ny)
    a, b = idx[:-1, :-1].ravel(), idx[1:, :-1].ravel()
    c, d = idx[1:, 1:].ravel(), idx[:-1, 1:].ravel()
    F = [np.stack([a, b, c], 1), np.stack([a, c, d], 1)]                  # 윗면 (위쪽)
    F += [np.stack([a, c, b], 1) + off, np.stack([a, d, c], 1) + off]     # 바닥 (아래)

    def wall(line, outward_flip):
        p, q = line[:-1], line[1:]
        t1 = np.stack([p, q, q + off], 1)
        t2 = np.stack([p, q + off, p + off], 1)
        w = np.concatenate([t1, t2])
        return w[:, ::-1] if outward_flip else w

    F.append(wall(idx[:, 0], True))          # y 최소 (바깥 = -y)
    F.append(wall(idx[:, -1], False))        # y 최대
    F.append(wall(idx[0, :], False))         # x 최소
    F.append(wall(idx[-1, :], True))         # x 최대
    return V, np.concatenate(F)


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


def grid(x0, x1, step, extra=()):
    n = max(1, math.ceil((x1 - x0) / step))
    g = set(np.round(np.linspace(x0, x1, n + 1), 6))
    g |= {round(e, 6) for e in extra if x0 < e < x1}
    return np.array(sorted(g))


def parse_args(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--width", type=float, default=1100.0, help="가로(코스 폭) mm")
    ap.add_argument("--length", type=float, default=500.0, help="진행 방향 mm")
    ap.add_argument("--height", type=float, default=50.0, help="블록 높이 mm")
    ap.add_argument("--floor", type=float, default=3.0, help="가장 깊은 곳 바닥 두께 mm (깊이 = height - floor)")
    ap.add_argument("--lip", type=float, default=5.0, help="양쪽 테두리 평평한 폭 mm")
    ap.add_argument("--ramp", type=float, default=150.0, help="테두리에서 바닥까지 곡면 길이 mm")
    ap.add_argument("--fuzz", type=float, default=0.3, help="요철 크기 mm (+-). 0이면 매끈")
    ap.add_argument("--fuzz_dist", type=float, default=0.8, help="요철 점 간격 mm")
    ap.add_argument("--edge_fade", type=float, default=3.0, help="조각 경계에서 요철을 줄이는 폭 mm")
    ap.add_argument("--bed", type=float, default=250.0, help="조각 최대 크기 mm")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default="cad/pit")
    a = ap.parse_args(argv)
    if 2 * (a.lip + a.ramp) > a.length:
        raise SystemExit("lip + ramp 가 진행 길이의 절반보다 김")
    return a


def main(argv=None):
    a = parse_args(argv)

    half = a.length / 2.0
    ny = max(1, math.ceil(a.width / a.bed))
    pw = a.width / ny
    if half > a.bed:
        raise SystemExit(f"진행 방향 반쪽 {half:.0f}mm 가 bed 보다 큼")

    step = a.fuzz_dist if a.fuzz > 0 else 2.0
    xs = grid(0.0, half, step, extra=(a.lip, a.lip + a.ramp))
    ys = grid(0.0, pw, step)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    Z = profile(X, a)
    if a.fuzz > 0:
        rng = np.random.default_rng(a.seed)
        noise = rng.uniform(-a.fuzz, a.fuzz, Z.shape)
        dist = np.minimum.reduce([X, half - X, Y, pw - Y])          # 조각 경계까지 거리
        fade = np.clip(dist / a.edge_fade, 0.0, 1.0)
        Z = np.minimum(Z + noise * fade, a.height)                   # 위로는 블록 높이를 넘지 않게
    V, F = heightfield_solid(xs, ys, Z)
    out = Path(a.out)
    write_stl(out / "pit_piece.stl", V, F)

    # 확인용 단면 정보
    print(f"구덩이 {a.width:.0f} x {a.length:.0f} x {a.height:.0f}, 깊이 {a.height - a.floor:.0f}mm "
          f"(테두리 {a.lip:.0f} + 곡면 {a.ramp:.0f} + 바닥 평평 {a.length - 2 * (a.lip + a.ramp):.0f})")
    print(f"pit_piece.stl: {half:.0f} x {pw:.0f} x {a.height:.0f}, 삼각형 {len(F)}, "
          f"출력 {2 * ny}개 (진행 방향 2개는 180도 돌려 맞댐, 가로 {ny}개)")
    print(f"요철 +-{a.fuzz}mm, 간격 {a.fuzz_dist}mm")


if __name__ == "__main__":
    main()
