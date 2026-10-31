"""계단 MDF 받침 레이저 커팅 도면 (DXF + SVG + 미리보기 PNG).

계단 전체: 600(진행) x 1100(가로) x 240(높이), 단 4개.
각 단은 3D 프린팅 블록 150 x 1100 x 60 (같은 파일 4번 출력).
  1단 블록은 바닥에 바로 놓고, 2~4단 블록을 MDF 받침 위에 올린다.
  MDF 받침: 단 3개, 디딤판 윗면 = 60, 120, 180 (1단 블록 뒤 x=150 부터 시작)
  옆판(세로, 진행 방향) 단 높이 = 위 값 - 두께 t

구조 (격자 끼움, 접착제 없이 자리 잡힘):
  - 옆판(stringer)  : 톱니 모양, n_str 장. 위쪽에서 반만큼 홈
  - 앞판(riser)     : 각 단 앞면 4장 + 뒷판 1장. 아래쪽에서 반만큼 홈 (옆판과 교차)
  - 디딤판(tread)   : 150 x 1100, 4장. 옆판/앞판 위에 올림 (그 위에 그레이팅)

    python3 scripts/make_stair_mdf.py                 # 5mm MDF, 받침 3단 (60/120/180)
    python3 scripts/make_stair_mdf.py --t 3 --n_str 9
    python3 scripts/make_stair_mdf.py --fit 0.1       # 홈을 0.1mm 넓게 (헐렁하게)

출력: cad/stair/sheet_N.dxf (레이어 CUT=자르기, LABEL=각인/끄기), sheet_N.svg, preview.png
좌표 단위 mm. 필요: numpy, manifold3d (조립 검사용), matplotlib (미리보기용)
"""
import argparse
from pathlib import Path

import numpy as np
import manifold3d as m3


# ---------------- 부품 ----------------
def rect(x0, y0, x1, y1):
    return m3.CrossSection([[(x0, y0), (x1, y0), (x1, y1), (x0, y1)]])


def stair_layout(a):
    """앞판 위치 x와 높이, 옆판 y 위치."""
    risers = []                                            # (이름, x0, 높이)
    for k in range(a.steps):
        risers.append((f"R{k + 1}", a.tread * k, a.grate_bottom[k] - a.t))
    risers.append(("RB", a.tread * a.steps - a.t, a.grate_bottom[-1] - a.t))   # 뒷판
    ys = [i * (a.width - a.t) / (a.n_str - 1) for i in range(a.n_str)]
    return risers, ys


def stringer(a, risers):
    """옆판 (x, z) 평면. 톱니 + 위에서 앞판 높이의 반만큼 홈.
    (아래에서 파면 앞판이 단 앞 모서리에 있어서 낮은 단 쪽이 떨어져 나감)"""
    s = None
    for k in range(a.steps):
        r = rect(a.tread * k, 0.0, a.tread * (k + 1), a.grate_bottom[k] - a.t)
        s = r if s is None else s + r
    w = a.t + a.fit
    for _, x0, h in risers:
        s = s - rect(x0 - a.fit / 2, h / 2.0, x0 - a.fit / 2 + w, h + 1.0)
    return s


def riser(a, h, ys):
    """앞판 (y, z) 평면. 아래에서 반만큼 홈 (옆판 자리)."""
    s = rect(0.0, 0.0, a.width, h)
    w = a.t + a.fit
    for y0 in ys:
        s = s - rect(y0 - a.fit / 2, -1.0, y0 - a.fit / 2 + w, h / 2.0)
    return s


def tread(a):
    return rect(0.0, 0.0, a.tread, a.width)


# ---------------- 조립 검사 ----------------
def check_assembly(a, risers, ys, S, R):
    """3D 로 세워서 서로 겹치는지, 윗면 높이가 맞는지 확인."""
    t = a.t
    parts = []
    for y0 in ys:   # 옆판: (x, z) 를 y 방향으로 t 두께
        m = m3.Manifold.extrude(S, t)                       # (x, z->y, 두께->z) 이므로 축 바꿈
        m = m.transform([[1, 0, 0, 0], [0, 0, 1, y0], [0, 1, 0, 0]])
        parts.append(("str", m))
    for (name, x0, h), cs in zip(risers, R):   # 앞판: (y, z) 를 x 방향 t 두께
        m = m3.Manifold.extrude(cs, t)
        m = m.transform([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]])
        parts.append((name, m))
    for k in range(a.steps):
        m = m3.Manifold.extrude(tread(a), t).translate((a.tread * k, 0.0, a.grate_bottom[k] - t))
        parts.append((f"T{k + 1}", m))
    worst = 0.0
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            worst = max(worst, (parts[i][1] ^ parts[j][1]).volume())
    # 각 디딤판 아래가 받쳐지는지: 디딤판 바로 아래 0.5mm 띠와 받침 부품이 닿는 면적
    base = None
    for n, m in parts:
        if not n.startswith("T"):
            base = m if base is None else base + m
    ok = []
    for k in range(a.steps):
        z = a.grate_bottom[k] - t
        band = m3.Manifold.extrude(tread(a), 0.5).translate((a.tread * k, 0.0, z - 0.5))
        ok.append((band ^ base).volume() / 0.5)
    bb = None
    for _, m in parts:
        bb = m if bb is None else bb + m
    lo, hi = np.array(bb.bounding_box()[:3]), np.array(bb.bounding_box()[3:])
    return worst, ok, hi - lo


# ---------------- 배치 / 저장 ----------------
def polys(cs):
    return [np.array(p) for p in cs.to_polygons()]


def place(items, bed_w, bed_h, gap, margin):
    """선반식 배치. items: [(이름, CrossSection)] -> [[(이름, 다각형들, dx, dy)]] 시트별."""
    norm = []
    for name, cs in items:                                 # 긴 변을 가로로 (세로에 안 들어가면)
        b = cs.bounds()
        if b[3] - b[1] > b[2] - b[0]:
            cs = cs.rotate(90)
        norm.append((name, cs))
    norm.sort(key=lambda it: -(it[1].bounds()[3] - it[1].bounds()[1]))
    # 선반식 first-fit: 기존 시트의 선반에 들어가면 넣고, 아니면 새 선반, 아니면 새 시트
    sheets = []                                            # [{"items": [], "shelves": [[y, h, x]], "top": y}]
    for name, cs in norm:
        b = cs.bounds()
        w, h = b[2] - b[0], b[3] - b[1]
        if w > bed_w - 2 * margin or h > bed_h - 2 * margin:
            raise SystemExit(f"{name} ({w:.0f} x {h:.0f}) 이 작업 영역보다 큼")
        spot = None
        for sh in sheets:
            for shelf in sh["shelves"]:
                if h <= shelf[1] and shelf[2] + w <= bed_w - margin:
                    spot = (sh, shelf)
                    break
            if spot is None and sh["top"] + h <= bed_h - margin:
                shelf = [sh["top"], h, margin]
                sh["shelves"].append(shelf)
                sh["top"] += h + gap
                spot = (sh, shelf)
            if spot:
                break
        if spot is None:
            sh = {"items": [], "shelves": [[margin, h, margin]], "top": margin + h + gap}
            sheets.append(sh)
            spot = (sh, sh["shelves"][0])
        sh, shelf = spot
        sh["items"].append((name, polys(cs.translate((shelf[2] - b[0], shelf[0] - b[1])))))
        shelf[2] += w + gap
    return [sh["items"] for sh in sheets]


def write_dxf(path, sheet, bed_w, bed_h):
    L = ["0", "SECTION", "2", "HEADER", "9", "$INSUNITS", "70", "4", "0", "ENDSEC",
         "0", "SECTION", "2", "TABLES", "0", "TABLE", "2", "LAYER", "70", "2",
         "0", "LAYER", "2", "CUT", "70", "0", "62", "7", "6", "CONTINUOUS",
         "0", "LAYER", "2", "LABEL", "70", "0", "62", "1", "6", "CONTINUOUS",
         "0", "ENDTAB", "0", "ENDSEC", "0", "SECTION", "2", "ENTITIES"]
    for name, ps in sheet:
        for p in ps:
            L += ["0", "POLYLINE", "8", "CUT", "66", "1", "70", "1"]
            for x, y in p:
                L += ["0", "VERTEX", "8", "CUT", "10", f"{x:.3f}", "20", f"{y:.3f}"]
            L += ["0", "SEQEND", "8", "CUT"]
        c = np.concatenate(ps)
        cx, cy = c[:, 0].min() + 8, c[:, 1].min() + 6
        L += ["0", "TEXT", "8", "LABEL", "10", f"{cx:.1f}", "20", f"{cy:.1f}", "40", "6", "1", name]
    L += ["0", "ENDSEC", "0", "EOF"]
    path.write_text("\n".join(L) + "\n")


def write_svg(path, sheet, bed_w, bed_h):
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{bed_w}mm" height="{bed_h}mm" '
           f'viewBox="0 0 {bed_w} {bed_h}">',
           f'<rect x="0" y="0" width="{bed_w}" height="{bed_h}" fill="none" stroke="#bbb" stroke-width="0.5"/>']
    for name, ps in sheet:
        for p in ps:
            pts = " ".join(f"{x:.3f},{bed_h - y:.3f}" for x, y in p)
            out.append(f'<polygon points="{pts}" fill="none" stroke="#000" stroke-width="0.1"/>')
        c = np.concatenate(ps)
        out.append(f'<text x="{c[:, 0].min() + 8:.1f}" y="{bed_h - c[:, 1].min() - 6:.1f}" '
                   f'font-size="6" fill="red">{name}</text>')
    out.append("</svg>")
    path.write_text("\n".join(out) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--t", type=float, default=5.0, help="MDF 두께 mm (실제로 재서 넣을 것)")
    ap.add_argument("--fit", type=float, default=0.0, help="홈 폭 추가 mm (+면 헐렁, -면 빡빡). 레이저 커프 고려")
    ap.add_argument("--n_str", type=int, default=7, help="옆판 개수 (얇으면 늘릴 것)")
    ap.add_argument("--steps", type=int, default=3, help="MDF 받침 단 수")
    ap.add_argument("--tread", type=float, default=150.0, help="디딤판 깊이 mm")
    ap.add_argument("--rise", type=float, default=60.0, help="단 높이 mm")
    ap.add_argument("--grate", type=float, default=0.0, help="받침 위에 올리는 프린팅 판 두께 mm (블록 통째로 올리면 0)")
    ap.add_argument("--width", type=float, default=1100.0)
    ap.add_argument("--bed", type=float, nargs=2, default=[1300.0, 900.0], help="레이저 작업 영역 mm")
    ap.add_argument("--gap", type=float, default=6.0, help="부품 사이 간격 mm")
    ap.add_argument("--margin", type=float, default=10.0)
    ap.add_argument("--out", default="cad/stair")
    a = ap.parse_args()
    a.grate_bottom = [a.rise * (k + 1) - a.grate for k in range(a.steps)]

    risers, ys = stair_layout(a)
    S = stringer(a, risers)
    R = [riser(a, h, ys) for _, _, h in risers]

    for name, cs in [("옆판", S)] + [(n, c) for (n, _, _), c in zip(risers, R)]:
        if len(cs.decompose()) != 1:
            raise SystemExit(f"{name} 이 여러 조각으로 나뉨 ({len(cs.decompose())}개)")
    worst, support, size = check_assembly(a, risers, ys, S, R)
    print(f"MDF {a.t}mm, 옆판 {a.n_str}장 (간격 {(a.width - a.t) / (a.n_str - 1):.0f}mm)")
    print(f"디딤판 윗면 높이: {[round(z, 1) for z in a.grate_bottom]}")
    print(f"조립 크기 {np.round(size, 1)}, 부품끼리 최대 겹침 {worst:.3f} mm3")
    print("디딤판 아래 받침 면적(mm2):", [round(v) for v in support])

    items = [(f"S{i + 1}", S) for i in range(a.n_str)]
    items += [(f"{n} h{h:.0f}", cs) for (n, _, h), cs in zip(risers, R)]
    items += [(f"T{k + 1}", tread(a)) for k in range(a.steps)]
    sheets = place(items, a.bed[0], a.bed[1], a.gap, a.margin)

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    for old in list(out.glob("sheet_*.dxf")) + list(out.glob("sheet_*.svg")):
        old.unlink()
    for i, sh in enumerate(sheets):
        write_dxf(out / f"sheet_{i + 1}.dxf", sh, *a.bed)
        write_svg(out / f"sheet_{i + 1}.svg", sh, *a.bed)
        print(f"sheet_{i + 1}: {', '.join(n for n, _ in sh)}")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(1, len(sheets), figsize=(7 * len(sheets), 5.2))
        for ax, (i, sh) in zip(np.atleast_1d(axs), enumerate(sheets)):
            ax.add_patch(plt.Rectangle((0, 0), *a.bed, fill=False, ec="#999"))
            for name, ps in sh:
                for p in ps:
                    ax.fill(p[:, 0], p[:, 1], fc="#d9b98c", ec="k", lw=0.4)
                c = np.concatenate(ps)
                ax.text(c[:, 0].min() + 8, c[:, 1].min() + 8, name, fontsize=7, color="r")
            ax.set_xlim(-10, a.bed[0] + 10)
            ax.set_ylim(-10, a.bed[1] + 10)
            ax.set_aspect("equal")
            ax.set_title(f"sheet {i + 1} ({a.bed[0]:.0f} x {a.bed[1]:.0f}, MDF {a.t} mm)")
        plt.savefig(out / "preview.png", dpi=80, bbox_inches="tight")
    except ImportError:
        pass


if __name__ == "__main__":
    main()
