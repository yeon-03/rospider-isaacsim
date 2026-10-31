"""과속방지턱 3D 프린팅용 STL 생성.

단면은 obstacle_sweep.py 의 bump_profile 과 같은 원호형.
프린터 베드에 들어가도록 진행 방향(x)과 가로 방향(y)으로 조각을 나눠 저장한다.

    python3 scripts/make_bump_stl.py                       # 기본: 높이 80, 진행 400, 가로 500 (mm)
    python3 scripts/make_bump_stl.py --length 500 --bed 250

좌표: x=진행 방향, y=가로(턱 길이 방향), z=위. 단위 mm. 바닥면 z=0.
외부 패키지 없이 바이너리 STL 을 직접 쓴다.
"""
import argparse
import math
import struct
from pathlib import Path


def bump_profile(x, h, w):
    """obstacle_sweep.py 와 같은 원호형 단면. x는 턱 시작점 기준 (0~w)."""
    if x <= 0.0 or x >= w:
        return 0.0
    r = (w * w / 4.0 + h * h) / (2.0 * h)
    d = x - w / 2.0
    return max(0.0, math.sqrt(max(0.0, r * r - d * d)) - (r - h))


def normal(a, b, c):
    ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
    nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
    n = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
    return (nx / n, ny / n, nz / n)


def write_stl(path, tris, name):
    with open(path, "wb") as f:
        f.write(name.encode()[:80].ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for a, b, c in tris:
            f.write(struct.pack("<3f", *normal(a, b, c)))
            for p in (a, b, c):
                f.write(struct.pack("<3f", *p))
            f.write(b"\0\0")


def piece(xs, zs, y0, y1):
    """단면 (xs, zs) 위쪽 곡선 + 평평한 바닥을 y0~y1 로 압출한 닫힌 솔리드. 바깥 방향 법선."""
    tris = []
    n = len(xs)
    for i in range(n - 1):
        xa, xb, za, zb = xs[i], xs[i + 1], zs[i], zs[i + 1]
        # 윗면 (위쪽 바라봄)
        tris.append(((xa, y0, za), (xb, y0, zb), (xb, y1, zb)))
        tris.append(((xa, y0, za), (xb, y1, zb), (xa, y1, za)))
        # 바닥면 (아래)
        tris.append(((xa, y0, 0.0), (xa, y1, 0.0), (xb, y1, 0.0)))
        tris.append(((xa, y0, 0.0), (xb, y1, 0.0), (xb, y0, 0.0)))
        # 옆면 y0 (-y 방향)
        tris.append(((xa, y0, 0.0), (xb, y0, 0.0), (xb, y0, zb)))
        tris.append(((xa, y0, 0.0), (xb, y0, zb), (xa, y0, za)))
        # 옆면 y1 (+y 방향)
        tris.append(((xa, y1, 0.0), (xb, y1, zb), (xb, y1, 0.0)))
        tris.append(((xa, y1, 0.0), (xa, y1, za), (xb, y1, zb)))
    # 앞뒤 끝면 (x 최소: -x, x 최대: +x)
    x0, z0 = xs[0], zs[0]
    tris.append(((x0, y0, 0.0), (x0, y0, z0), (x0, y1, z0)))
    tris.append(((x0, y0, 0.0), (x0, y1, z0), (x0, y1, 0.0)))
    x1, z1 = xs[-1], zs[-1]
    tris.append(((x1, y0, 0.0), (x1, y1, z1), (x1, y0, z1)))
    tris.append(((x1, y0, 0.0), (x1, y1, 0.0), (x1, y1, z1)))
    return tris


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--height", type=float, default=80.0, help="턱 높이 mm")
    ap.add_argument("--length", type=float, default=400.0, help="진행 방향 폭 mm (시뮬 기본 0.40m)")
    ap.add_argument("--width", type=float, default=500.0, help="가로 길이 mm (코스 폭)")
    ap.add_argument("--bed", type=float, default=200.0, help="조각 최대 크기 mm (베드보다 조금 작게)")
    ap.add_argument("--min_edge", type=float, default=2.0, help="가장자리 최소 두께 mm (0이면 칼날처럼 얇아져 출력 불가)")
    ap.add_argument("--seg", type=int, default=160, help="단면 분할 수 (전체 길이 기준)")
    ap.add_argument("--out", default="cad/bump", help="출력 폴더")
    a = ap.parse_args()

    nx = max(1, math.ceil(a.length / a.bed))
    ny = max(1, math.ceil(a.width / a.bed))
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    tag = f"h{a.height:.0f}_l{a.length:.0f}_w{a.width:.0f}"

    for ix in range(nx):
        xa, xb = a.length * ix / nx, a.length * (ix + 1) / nx
        k = max(2, round(a.seg * (xb - xa) / a.length))
        xs = [xa + (xb - xa) * i / k for i in range(k + 1)]
        zs = [max(a.min_edge, bump_profile(x, a.height, a.length)) for x in xs]
        for iy in range(ny):
            ya, yb = a.width * iy / ny, a.width * (iy + 1) / ny
            # 조각마다 원점으로 옮겨서 저장 (슬라이서에서 바로 베드 위에 놓이게)
            tris = piece([x - xa for x in xs], zs, 0.0, yb - ya)
            name = f"bump_{tag}_x{ix + 1}of{nx}_y{iy + 1}of{ny}.stl"
            write_stl(out / name, tris, name)
            print(f"{name}: {xb - xa:.0f} x {yb - ya:.0f} x {max(zs):.1f} mm, 삼각형 {len(tris)}")

    if nx * ny > 1:
        tris = piece(
            [a.length * i / a.seg for i in range(a.seg + 1)],
            [max(a.min_edge, bump_profile(a.length * i / a.seg, a.height, a.length)) for i in range(a.seg + 1)],
            0.0, a.width)
        name = f"bump_{tag}_full.stl"
        write_stl(out / name, tris, name)
        print(f"{name}: 전체 모양 확인용 (조각 안 나눔)")


if __name__ == "__main__":
    main()
