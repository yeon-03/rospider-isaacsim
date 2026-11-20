"""인두기 모양 용접 공구 STL 만들기 (3D 프린트용, 단위 mm). Isaac Sim 없이 돌아감.

joint5 혼(HX-12H 서보, link5)에 M3x10 나사 4개로 고정한다.
  나사(사용자가 잰 값): 머리 지름 5, 머리 두께 2, 몸통 지름 3, 길이 10
  혼(Hiwonder link5.STL에서 잰 값): 지름 19, 원판 두께 약 3.6, 구멍 4개가 반지름 7(PCD 14)에 90° 간격, 가운데에 혼 고정 나사

좌표: 원점 = 혼 윗면 중심, +z = 공구 축(팔 방향). 끝점(weld_tip) = (0, 0, 110).

실행:
    pip install trimesh manifold3d   # 한 번만
    python scripts/make_weld_iron_stl.py            # cad/weld_iron.stl, cad/weld_iron.png
"""
import os

import numpy as np
import trimesh

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "cad", "weld_iron.stl")

TOTAL_LEN = 110.0        # 혼 윗면부터 끝까지 (정해진 값)
# 받침(플랜지). 혼에 닿는 면
FLANGE_D = 22.0          # 혼(19)보다 조금 크게
FLANGE_H = 5.0           # 머리 자리 없이 머리는 윗면에 얹힘. 나사 10mm = 5 + 혼 3.6 + 아래로 1.4 나옴
# 나사 구멍
HOLE_PCD_R = 7.0         # 혼 구멍 반지름 위치
HOLE_D = 3.4             # M3 통과 구멍 (3 + 여유 0.4)
HEAD_D = 5.0             # 나사 머리 지름 (자리는 안 팜. 몸통과 겹치는지 확인용)
HEAD_DEPTH = 0.0         # 0이면 머리 자리 안 팜
# 밑면 가운데 홈: 혼 고정 나사 머리가 걸리지 않게 (가정: 머리 지름 6 이하, 높이 2 이하)
CENTER_RECESS_D = 7.0
CENTER_RECESS_H = 2.5
# 몸통 반지름 (r, z) 단면. 나사 머리와 드라이버가 몸통에 안 닿게 플랜지 위는 지름 8
PROFILE = [
    (0.0, 0.0),
    (FLANGE_D / 2, 0.0),
    (FLANGE_D / 2, FLANGE_H - 0.8),
    (FLANGE_D / 2 - 0.8, FLANGE_H),   # 모서리 모따기
    (4.0, FLANGE_H),                  # 굵은 원통 지름 8
    (4.0, 55.0),
    (2.5, 60.0),                      # 굵은 원통 → 가는 관
    (2.5, 96.0),                      # 가는 관 지름 5
    (0.5, TOTAL_LEN),                 # 끝 (지름 1, 프린트 가능한 굵기)
    (0.0, TOTAL_LEN),
]
SEG = 96


def cyl(d, h, z0, x=0.0, y=0.0):
    c = trimesh.creation.cylinder(radius=d / 2, height=h, sections=SEG)
    c.apply_translation((x, y, z0 + h / 2))
    return c


def build():
    body = trimesh.creation.revolve(np.array(PROFILE), sections=SEG)
    assert body.is_watertight
    cuts = [cyl(CENTER_RECESS_D, CENTER_RECESS_H + 0.01, -0.01)]
    for k in range(4):
        a = k * np.pi / 2
        x, y = HOLE_PCD_R * np.cos(a), HOLE_PCD_R * np.sin(a)
        cuts.append(cyl(HOLE_D, FLANGE_H + 0.2, -0.1, x, y))
        if HEAD_DEPTH > 0:
            cuts.append(cyl(HEAD_D, HEAD_DEPTH + 0.1, FLANGE_H - HEAD_DEPTH, x, y))
    return trimesh.boolean.difference([body] + cuts, engine="manifold")


def check(m):
    # 드라이버(지름 3 가정)가 머리 자리까지 위에서 곧게 닿는지: 구멍 위 원통이 몸통과 안 겹쳐야 함
    body_r_above = max(r for r, z in PROFILE if z > FLANGE_H)
    gap = HOLE_PCD_R - 1.5 - body_r_above
    head_edge = HOLE_PCD_R + HEAD_D / 2
    head_gap = HOLE_PCD_R - HEAD_D / 2 - body_r_above
    under_head = FLANGE_H - HEAD_DEPTH
    print(f"부피 {m.volume / 1000:.2f} cm3, PLA(1.24 g/cm3) 100% 채움이면 {m.volume / 1000 * 1.24:.1f} g")
    print(f"크기 {np.round(m.extents, 2).tolist()} mm, watertight {m.is_watertight}")
    print(f"드라이버(지름 3)와 몸통 간격 {gap:.1f} mm, 나사 머리와 몸통 간격 {head_gap:.1f} mm")
    print(f"나사 머리 바깥 끝 반지름 {head_edge:.1f} / 플랜지 윗면 평평한 곳 반지름 {FLANGE_D / 2 - 0.8}")
    print(f"나사 머리 밑 플랜지 {under_head} mm + 혼 3.6 mm → 10 mm 나사가 혼 밑으로 {10 - under_head - 3.6:.1f} mm 나옴")
    assert gap > 0 and head_gap > 0 and head_edge < FLANGE_D / 2 - 0.8


def preview(m, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    fig = plt.figure(figsize=(12, 6))
    for i, (elev, azim, title) in enumerate([(20, -60, "side"), (70, -60, "top (screw holes)"), (-70, -60, "bottom (horn side)")]):
        ax = fig.add_subplot(1, 3, i + 1, projection="3d")
        ax.add_collection3d(Poly3DCollection(m.triangles, facecolor=(0.75, 0.75, 0.8), edgecolor=(0.3, 0.3, 0.35), linewidth=0.05))
        ax.set_xlim(-15, 15); ax.set_ylim(-15, 15); ax.set_zlim(-5, 115 if i == 0 else 25)
        ax.set_box_aspect((30, 30, 120 if i == 0 else 30))
        ax.view_init(elev=elev, azim=azim); ax.set_title(title)
    plt.tight_layout(); plt.savefig(path, dpi=120)


if __name__ == "__main__":
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    m = build()
    check(m)
    m.export(OUT)
    preview(m, OUT.replace(".stl", ".png"))
    print("저장:", OUT)
