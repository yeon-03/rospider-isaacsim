#!/usr/bin/env python3
"""ROSpider stand: holds the body at its default standing height so the legs carry no load.

A smooth, hollow, tapered pedestal: rounded corners, filleted top and bottom edges, open
underneath, with a self-supporting (45 deg) inner ceiling, so it prints without supports.
Units: mm. Fits a Bambu X1C/P1S bed (256 x 256 x 256).

Defaults come from the robot's URDF in the default pose (DEFAULT_POSE, femur 0.838 / tibia
-0.838 rad): body underside 72 mm above the floor; its flat part spans x -60..+90 mm (forward),
y -30..+30 mm around the body origin; the hip servos hang 3 mm lower just outside that strip.

  pip install manifold3d trimesh
  python3 stand.py -o rospider_stand.stl
"""
import argparse
import math

import numpy as np
import trimesh
from manifold3d import CrossSection, JoinType, Manifold

BED = 256
SEG = 64            # segments per rounded corner circle


def rrect(w, d, r):
    """Rounded rectangle, centred."""
    r = max(0.01, min(r, w / 2 - 0.01, d / 2 - 0.01))
    return CrossSection.square([w - 2 * r, d - 2 * r], center=True).offset(r, JoinType.Round, circular_segments=SEG)


def slab(w, d, r, z):
    return Manifold.extrude(rrect(w, d, r), 0.01).translate([0, 0, z])


def pedestal(bw, bd, tw, td, r_b, r_t, h, fillet_b, fillet_t, steps=12):
    """Convex tapered rounded box, z 0..h, with the bottom and top edges rounded off: the hull of
    thin rounded-rectangle slices that follow quarter-circle profiles at both ends."""
    def size_at(z):         # taper between foot and top
        s = z / h
        return bw + s * (tw - bw), bd + s * (td - bd), r_b + s * (r_t - r_b)

    slices = []
    zs = [fillet_b * (1 - math.cos(a)) for a in np.linspace(0, math.pi / 2, steps)] + \
         [h - fillet_t + fillet_t * math.sin(a) for a in np.linspace(0, math.pi / 2, steps)]
    for z in zs:
        w, d, r = size_at(z)
        if z < fillet_b:                                         # bottom fillet: inset shrinks to 0
            inset = fillet_b - math.sqrt(max(0.0, fillet_b ** 2 - (fillet_b - z) ** 2))
        elif z > h - fillet_t:                                   # top fillet: inset grows to fillet_t
            inset = fillet_t - math.sqrt(max(0.0, fillet_t ** 2 - (z - (h - fillet_t)) ** 2))
        else:
            inset = 0.0
        slices.append(slab(w - 2 * inset, d - 2 * inset, r - inset, min(z, h - 0.01)))
    return Manifold.batch_hull(slices)


def build(a):
    h, (tw, td) = a.height, a.top
    bw, bd = tw + 2 * a.foot, td + 2 * a.foot
    if max(bw, bd) > BED or h > BED:
        raise SystemExit(f'{bw:.0f} x {bd:.0f} x {h:.0f} mm does not fit a {BED} mm bed; reduce --foot or --top')
    slope = math.atan2(a.foot, h)
    if math.degrees(slope) > 45:
        raise SystemExit('walls lean more than 45 deg; make --foot smaller or the stand taller')
    outer = pedestal(bw, bd, tw, td, a.radius + a.foot / 2, a.radius, h, a.fillet_bottom, a.fillet_top)

    # cavity: same taper, `wall` thick (measured square to the leaning wall), open at the bottom; its
    # ceiling narrows at 45 deg so it prints without bridging, leaving `plate` mm of solid top
    t = a.wall / math.cos(slope)
    cw, cd = bw - 2 * t, bd - 2 * t
    ceil = h - a.plate
    short = min(tw - 2 * t, td - 2 * t)
    roof = min(ceil * 0.6, short / 2 - 2)                      # 45 deg roof height
    z_roof = ceil - roof

    def cav(z):
        s = z / h
        return cw + s * (tw - bw), cd + s * (td - bd)
    w0, d0 = cav(z_roof)
    slices = [slab(cw + 2, cd + 2, a.radius + a.foot / 2 - t, -1),   # pokes out of the bottom
              slab(w0, d0, a.radius - t / 2, z_roof),
              slab(w0 - 2 * roof, d0 - 2 * roof, max(1.0, a.radius - t / 2 - roof), ceil)]
    cavity = Manifold.batch_hull(slices)
    return outer - cavity


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--height', type=float, default=72.0,
                    help='floor -> body underside in the default standing pose (mm)')
    ap.add_argument('--top', type=float, nargs=2, metavar=('W', 'D'), default=(145.0, 56.0),
                    help='top face (mm): must fit the flat strip under the body, clear of the hip servos')
    ap.add_argument('--foot', type=float, default=25.0, help='how much wider the foot is on each side (mm)')
    ap.add_argument('--radius', type=float, default=14.0, help='top corner radius (mm)')
    ap.add_argument('--fillet-top', type=float, default=5.0, help='rounding of the top edge (mm)')
    ap.add_argument('--fillet-bottom', type=float, default=1.5, help='rounding of the bed edge (mm)')
    ap.add_argument('--wall', type=float, default=3.0)
    ap.add_argument('--plate', type=float, default=4.0, help='solid top thickness (mm)')
    ap.add_argument('-o', '--out', default='rospider_stand.stl')
    a = ap.parse_args()
    m = build(a).to_mesh()
    tm = trimesh.Trimesh(np.asarray(m.vert_properties)[:, :3], np.asarray(m.tri_verts))
    tm.export(a.out)
    ext = tm.bounds[1] - tm.bounds[0]
    print(f'{a.out}: {ext[0]:.0f} x {ext[1]:.0f} x {ext[2]:.1f} mm, watertight={tm.is_watertight}, '
          f'volume {tm.volume / 1000:.0f} cm3 (~{tm.volume / 1000 * 1.24:.0f} g PLA at 100% infill)')


if __name__ == '__main__':
    main()
