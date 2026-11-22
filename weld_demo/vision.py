# encoding: utf-8
"""Yellow-tape detection on a grey board and camera <-> arm frame maths (numpy + OpenCV only)."""
import math
import warnings

import cv2
import numpy as np

YELLOW_LO = (20, 140, 120)      # OpenCV HSV (H 0-180); tape measured H 26-28, S 166-211, V 200+
YELLOW_HI = (36, 255, 255)      # cardboard (H 16-20, S ~100) must stay out


def find_tapes(bgr, min_area=150):
    """Yellow blobs, largest first, as a list of (mask, (u, v) centroid)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, YELLOW_LO, YELLOW_HI)
    k = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(cv2.morphologyEx(mask, cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE, k)
    n, labels, stats, cents = cv2.connectedComponentsWithStats(mask)
    blobs = [(stats[i, cv2.CC_STAT_AREA], i) for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= min_area]
    blobs.sort(reverse=True)
    return [(labels == i, tuple(cents[i])) for _, i in blobs]


def _deproject(depth_m, vs, us, K):
    z = depth_m[vs, us]
    return np.stack([(us - K[0, 2]) * z / K[0, 0], (vs - K[1, 2]) * z / K[1, 1], z], axis=1)


def fit_plane(P, tol=0.002, iters=150, seed=0):
    """RANSAC plane through 3D points (metres): (centroid, unit normal, inlier mask), or None.
    Robust to a second surface in the patch (e.g. where the board meets a wall)."""
    if len(P) < 30:
        return None
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        inl = np.abs((P - a) @ n) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < 30:
        return None
    Q = P[best]                                    # least-squares refit on the inliers
    c = Q.mean(axis=0)
    n = np.linalg.svd(Q - c, full_matrices=False)[2][-1]
    return c, n, best


def tape_point(depth_m, mask, K, ring=40, max_pts=3000):
    """3D point (camera frame, metres) of a tape's centre; None if it cannot be measured.

    A single depth pixel is noisy and the board has holes, but the board is flat: fit a plane
    (RANSAC) to the valid depth in a `ring`-px patch around the tape, then intersect the camera ray
    through the tape's centre (from the colour image) with it. Thousands of pixels average the
    noise out. If the tape's own depth disagrees with that plane (it sits on another surface than
    most of the patch), its own median depth is used instead."""
    valid = (depth_m > 0.05) & (depth_m < 2.0)
    m8 = mask.astype(np.uint8)
    ov, ou = np.nonzero(cv2.erode(m8, np.ones((5, 5), np.uint8)).astype(bool) & valid)
    own = np.median(_deproject(depth_m, ov, ou, K), axis=0) if len(ou) >= 20 else None
    patch = (cv2.dilate(m8, np.ones((2 * ring + 1, 2 * ring + 1), np.uint8)).astype(bool) & valid
             & ~cv2.dilate(m8, np.ones((7, 7), np.uint8)).astype(bool))   # tape edges excluded
    vs, us = np.nonzero(patch)
    if len(us) > max_pts:
        keep = np.random.default_rng(1).choice(len(us), max_pts, replace=False)
        vs, us = vs[keep], us[keep]
    plane = fit_plane(_deproject(depth_m, vs, us, K))
    if plane is None:
        return own
    c, n, _ = plane
    vs, us = np.nonzero(mask)
    ray = np.array([(us.mean() - K[0, 2]) / K[0, 0], (vs.mean() - K[1, 2]) / K[1, 1], 1.0])
    if abs(n @ ray) < 1e-3:
        return own
    p = ray * (n @ c) / (n @ ray)
    if own is not None and abs(own[2] - p[2]) > 0.006:
        return own
    return p


def median_depth(depths):
    """Per-pixel median of several depth frames, ignoring holes (0)."""
    d = np.stack(depths).astype(np.float32)
    d[d <= 0] = np.nan
    with warnings.catch_warnings():     # all-hole pixels -> NaN -> 0
        warnings.simplefilter('ignore', RuntimeWarning)
        m = np.nanmedian(d, axis=0)
    return np.nan_to_num(m)


def find_seam(depth_m, K, exclude=None, step=2, fold_band=0.015, min_angle=20, min_frac=0.1,
              n_sample=8000, iters=200):
    """Weld seam where two flat surfaces meet (e.g. a plate and a wall: a fillet joint).

    Fits a plane to the biggest surface (RANSAC), then a second one to the rest, refits both on
    points more than `fold_band` m from their intersection (right at the fold the depth camera's
    light bounces between the two faces and rounds the corner off), and returns
    {'p0', 'dir', 'normals', 'centroids'} in camera frame with each normal pointing towards the
    camera, or None if there is no second surface at least `min_angle` deg off the first."""
    valid = (depth_m > 0.05) & (depth_m < 2.0)
    if exclude is not None:
        valid &= ~exclude
    vs, us = np.nonzero(valid[::step, ::step])
    vs, us = vs * step, us * step
    P = _deproject(depth_m, vs, us, K)
    if len(P) < 500 // (step // 2) ** 2:
        return None
    rng = np.random.default_rng(2)
    sample = P[rng.choice(len(P), min(len(P), n_sample), replace=False)]
    first = fit_plane(sample, tol=0.003, iters=iters)
    if first is None:
        return None
    rest = sample[~first[2]]
    second = fit_plane(rest, tol=0.003, iters=iters) if len(rest) >= min_frac * len(sample) else None
    if second is None or second[2].sum() < min_frac * len(sample):
        return None
    planes = [first[:2], second[:2]]
    if math.degrees(math.acos(min(1.0, abs(planes[0][1] @ planes[1][1])))) < min_angle:
        return None

    def line(planes):
        (c1, n1), (c2, n2) = planes
        d = np.cross(n1, n2)
        d /= np.linalg.norm(d)
        p0 = np.linalg.solve(np.array([n1, n2, d]), np.array([n1 @ c1, n2 @ c2, 0.0]))
        return p0, d

    p0, d = line(planes)
    off = P - p0
    far = np.linalg.norm(off - np.outer(off @ d, d), axis=1) > fold_band
    refit = []
    for c, n in planes:          # each plane again, on its own points away from the fold
        own = far & (np.abs((P - c) @ n) < 0.006)
        if own.sum() < 100:
            return None
        Q = P[own]
        cq = Q.mean(axis=0)
        nq = np.linalg.svd(Q - cq, full_matrices=False)[2][-1]
        refit.append((cq, nq if nq @ cq < 0 else -nq))     # camera is at the origin
    p0, d = line(refit)
    return {'p0': p0, 'dir': d, 'normals': [n for _, n in refit], 'centroids': [c for c, _ in refit]}


def seam_point(uv, K, seam):
    """Point on the seam line closest to the camera ray through pixel uv (a tape's centre)."""
    r = np.array([(uv[0] - K[0, 2]) / K[0, 0], (uv[1] - K[1, 2]) / K[1, 1], 1.0])
    r /= np.linalg.norm(r)
    p0, d = seam['p0'], seam['dir']
    # closest points of two lines: camera ray s*r and seam p0 + t*d
    b = r @ d
    denom = 1 - b * b
    if denom < 1e-6:
        return None
    t = (b * (r @ p0) - (d @ p0)) / denom
    return p0 + t * d


def fit_rigid(cam, arm):
    """Least-squares R, t with arm = R @ cam + t (Kabsch). Returns R, t, per-point residuals (m)."""
    P, Q = np.asarray(cam, float), np.asarray(arm, float)
    pc, qc = P.mean(0), Q.mean(0)
    U, _, Vt = np.linalg.svd((P - pc).T @ (Q - qc))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    t = qc - R @ pc
    return R, t, np.linalg.norm(P @ R.T + t - Q, axis=1)


def draw(bgr, tapes, labels):
    out = bgr.copy()
    for (mask, (u, v)), name in zip(tapes, labels):
        cnts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(out, cnts, -1, (0, 0, 255), 2)
        cv2.putText(out, name, (int(u) + 8, int(v) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    if len(tapes) >= 2:
        cv2.line(out, tuple(int(c) for c in tapes[0][1]), tuple(int(c) for c in tapes[1][1]), (255, 0, 0), 2)
    return out


def view_image(bgr, depth_m, K=None, tapes=(), seam=None, text=''):
    """Colour image | coloured depth side by side (depth blue 15 cm .. red 60 cm, black = no depth),
    with yellow tapes outlined and the weld seam drawn in magenta when given."""
    out = bgr.copy()
    for mask, (u, v) in tapes:
        cnts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(out, cnts, -1, (0, 0, 255), 2)
    if seam is not None and K is not None:
        pts = [seam['p0'] + s * seam['dir'] for s in np.linspace(-0.4, 0.4, 81)]
        px = [(int(K[0, 0] * p[0] / p[2] + K[0, 2]), int(K[1, 1] * p[1] / p[2] + K[1, 2])) for p in pts if p[2] > 0.05]
        for a, b in zip(px, px[1:]):
            cv2.line(out, a, b, (255, 0, 255), 2)
    d = cv2.applyColorMap(np.clip((depth_m - 0.15) / 0.45 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_JET)
    d[depth_m <= 0] = 0
    if d.shape[:2] != out.shape[:2]:
        d = cv2.resize(d, (out.shape[1], out.shape[0]), interpolation=cv2.INTER_NEAREST)
    info = f'tapes {len(tapes)}  seam {"OK" if seam is not None else "-"}  depth {np.mean(depth_m > 0) * 100:.0f}%'
    for img, t in ((out, info), (d, text)):
        cv2.putText(img, t, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
        cv2.putText(img, t, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    return np.hstack([out, d])
