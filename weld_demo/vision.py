# encoding: utf-8
"""Yellow-tape detection on a grey board and camera <-> arm frame maths (numpy + OpenCV only)."""
import cv2
import numpy as np

YELLOW_LO = (18, 80, 80)        # OpenCV HSV (H 0-180)
YELLOW_HI = (38, 255, 255)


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


def tape_point(depth_m, mask, K):
    """Median 3D point (camera frame, metres) of the tape's valid depth pixels; None if too few.
    The blob is eroded first so edge pixels, where depth jumps, are left out."""
    inner = cv2.erode(mask.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
    vs, us = np.nonzero(inner & (depth_m > 0.05) & (depth_m < 2.0))
    if len(us) < 20:
        return None
    z = depth_m[vs, us]
    pts = np.stack([(us - K[0, 2]) * z / K[0, 0], (vs - K[1, 2]) * z / K[1, 1], z], axis=1)
    return np.median(pts, axis=0)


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
