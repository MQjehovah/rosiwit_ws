#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Ground-plane constrained 3DoF visual odometry core (ROS-free).

Pure Python (stdlib only) so it can be unit-tested anywhere and imported by
the ROS1 plugin node on the robot (Python 2.7 compatible code).

Coordinate conventions:
  * base frame: x forward, y left, z up; ground plane z = 0.
  * camera optical frame: x right, y down, z forward.
  * pixel (u, v) + intrinsics -> ray in camera frame -> rotate to base frame
    with R_bc (base <- camera) -> intersect z = ground_z.
  * Tracked floor points give P (in previous base frame) and Q (in current
    base frame); solve P = R(theta) * Q + t.
"""
import math
import random

try:
    import numpy as _np
except Exception:
    _np = None


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


def _finite(x):
    return not (math.isnan(x) or math.isinf(x))


def quat_to_matrix(x, y, z, w):
    """Quaternion (x, y, z, w) -> 3x3 rotation matrix (rows)."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    x, y, z, w = x / n, y / n, z / n, w / n
    return [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ]


def backproject_to_ground(uvs, K, R_bc, t_bc,
                          ground_z=0.0, min_range=0.2, max_range=4.0):
    """Project pixels onto the ground plane in base frame.

    K: (fx, fy, cx, cy). R_bc: 3x3 list of rows (base <- camera).
    t_bc: camera origin in base frame (3-list).
    Returns a list aligned with ``uvs``: (x, y) or None if the ray misses
    the ground plane or lands outside [min_range, max_range].
    """
    fx, fy, cx, cy = K
    out = []
    for uv in uvs:
        u, v = float(uv[0]), float(uv[1])
        dx = (u - cx) / fx
        dy = (v - cy) / fy
        # ray direction in base frame; camera optical z is 1.0
        rx = R_bc[0][0] * dx + R_bc[0][1] * dy + R_bc[0][2]
        ry = R_bc[1][0] * dx + R_bc[1][1] * dy + R_bc[1][2]
        rz = R_bc[2][0] * dx + R_bc[2][1] * dy + R_bc[2][2]
        if rz > -1e-6:
            out.append(None)
            continue
        s = (ground_z - t_bc[2]) / rz
        if not _finite(s) or s <= 0.0:
            out.append(None)
            continue
        px = t_bc[0] + s * rx
        py = t_bc[1] + s * ry
        r = math.hypot(px, py)
        if not _finite(r) or r < min_range or r > max_range:
            out.append(None)
            continue
        out.append((px, py))
    return out


def _fit_from_pairs(P, Q, idx):
    """Closed-form 2D rigid fit P ~= R(theta) Q + t on selected indices."""
    n = float(len(idx))
    pdx = sum(P[i][0] for i in idx) / n
    pdy = sum(P[i][1] for i in idx) / n
    qdx = sum(Q[i][0] for i in idx) / n
    qdy = sum(Q[i][1] for i in idx) / n
    a = b = 0.0
    for i in idx:
        px = P[i][0] - pdx
        py = P[i][1] - pdy
        qx = Q[i][0] - qdx
        qy = Q[i][1] - qdy
        a += px * qx + py * qy
        b += py * qx - px * qy
    theta = math.atan2(b, a)
    c, s = math.cos(theta), math.sin(theta)
    tx = pdx - (c * qdx - s * qdy)
    ty = pdy - (s * qdx + c * qdy)
    return theta, tx, ty


def _fit_rigid_2d_ransac_np(P, Q, threshold, iterations, min_inliers, seed):
    n = min(len(P), len(Q))
    fail = dict(ok=False, theta=0.0, tx=0.0, ty=0.0, inliers=0, rms=0.0)
    if n < 2:
        return fail
    Pa = _np.asarray(P[:n], dtype=_np.float64)
    Qa = _np.asarray(Q[:n], dtype=_np.float64)
    th2 = float(threshold) * float(threshold)
    rng = random.Random(seed)
    best_mask = None
    best_cnt = -1
    best_err = float('inf')
    best_th = (0.0, 0.0, 0.0)
    for _ in range(max(1, int(iterations))):
        i = rng.randrange(n)
        j = rng.randrange(n - 1)
        if j >= i:
            j += 1
        qdx = Qa[j, 0] - Qa[i, 0]
        qdy = Qa[j, 1] - Qa[i, 1]
        pdx = Pa[j, 0] - Pa[i, 0]
        pdy = Pa[j, 1] - Pa[i, 1]
        if math.hypot(qdx, qdy) < 1e-4 or math.hypot(pdx, pdy) < 1e-4:
            continue
        theta = wrap_pi(math.atan2(pdy, pdx) - math.atan2(qdy, qdx))
        c, s = math.cos(theta), math.sin(theta)
        tx = Pa[i, 0] - (c * Qa[i, 0] - s * Qa[i, 1])
        ty = Pa[i, 1] - (s * Qa[i, 0] + c * Qa[i, 1])
        ex = c * Qa[:, 0] - s * Qa[:, 1] + tx - Pa[:, 0]
        ey = s * Qa[:, 0] + c * Qa[:, 1] + ty - Pa[:, 1]
        e2 = ex * ex + ey * ey
        m = e2 <= th2
        cnt = int(_np.count_nonzero(m))
        if cnt > best_cnt:
            best_cnt = cnt
            best_mask = m
            best_err = float(e2[m].sum()) if cnt else 0.0
            best_th = (theta, tx, ty)
        elif cnt == best_cnt and cnt:
            err = float(e2[m].sum())
            if err < best_err:
                best_mask = m
                best_err = err
                best_th = (theta, tx, ty)
    if best_cnt < min(2, n):
        return fail
    # Refine on current inliers
    selP = Pa[best_mask]
    selQ = Qa[best_mask]
    mp = selP.mean(axis=0)
    mq = selQ.mean(axis=0)
    pc = selP - mp
    qc = selQ - mq
    a = float((pc[:, 0] * qc[:, 0] + pc[:, 1] * qc[:, 1]).sum())
    b = float((pc[:, 1] * qc[:, 0] - pc[:, 0] * qc[:, 1]).sum())
    theta = math.atan2(b, a)
    c, s = math.cos(theta), math.sin(theta)
    tx = float(mp[0] - (c * mq[0] - s * mq[1]))
    ty = float(mp[1] - (s * mq[0] + c * mq[1]))
    ex = c * Qa[:, 0] - s * Qa[:, 1] + tx - Pa[:, 0]
    ey = s * Qa[:, 0] + c * Qa[:, 1] + ty - Pa[:, 1]
    e2 = ex * ex + ey * ey
    m = e2 <= th2
    cnt = int(_np.count_nonzero(m))
    if cnt < min_inliers:
        return fail
    # one more refine on re-evaluated inliers
    selP = Pa[m]
    selQ = Qa[m]
    mp = selP.mean(axis=0)
    mq = selQ.mean(axis=0)
    pc = selP - mp
    qc = selQ - mq
    a = float((pc[:, 0] * qc[:, 0] + pc[:, 1] * qc[:, 1]).sum())
    b = float((pc[:, 1] * qc[:, 0] - pc[:, 0] * qc[:, 1]).sum())
    theta = math.atan2(b, a)
    c, s = math.cos(theta), math.sin(theta)
    tx = float(mp[0] - (c * mq[0] - s * mq[1]))
    ty = float(mp[1] - (s * mq[0] + c * mq[1]))
    ex = c * Qa[:, 0] - s * Qa[:, 1] + tx - Pa[:, 0]
    ey = s * Qa[:, 0] + c * Qa[:, 1] + ty - Pa[:, 1]
    e2 = ex * ex + ey * ey
    m = e2 <= th2
    cnt = int(_np.count_nonzero(m))
    if cnt < min_inliers:
        return fail
    rms = math.sqrt(float(e2[m].mean()))
    return dict(ok=True, theta=theta, tx=tx, ty=ty, inliers=cnt, rms=rms)


def fit_rigid_2d_ransac(P, Q, threshold=0.05, iterations=100,
                        min_inliers=20, seed=0):
    """Robustly solve P ~= R(theta) Q + t with 2-point RANSAC + Kabsch refine."""
    if _np is not None:
        return _fit_rigid_2d_ransac_np(P, Q, threshold, iterations,
                                       min_inliers, seed)
    n = min(len(P), len(Q))
    fail = dict(ok=False, theta=0.0, tx=0.0, ty=0.0, inliers=0, rms=0.0)
    if n < 2:
        return fail
    P = [(float(p[0]), float(p[1])) for p in P[:n]]
    Q = [(float(q[0]), float(q[1])) for q in Q[:n]]
    th2 = float(threshold) * float(threshold)
    rng = random.Random(seed)

    best_idx = []
    best_err = float('inf')
    best_th = (0.0, 0.0, 0.0)

    for _ in range(max(1, int(iterations))):
        i = rng.randrange(n)
        j = rng.randrange(n - 1)
        if j >= i:
            j += 1
        qdx = Q[j][0] - Q[i][0]
        qdy = Q[j][1] - Q[i][1]
        pdx = P[j][0] - P[i][0]
        pdy = P[j][1] - P[i][1]
        if math.hypot(qdx, qdy) < 1e-4 or math.hypot(pdx, pdy) < 1e-4:
            continue
        theta = wrap_pi(math.atan2(pdy, pdx) - math.atan2(qdy, qdx))
        c, s = math.cos(theta), math.sin(theta)
        tx = P[i][0] - (c * Q[i][0] - s * Q[i][1])
        ty = P[i][1] - (s * Q[i][0] + c * Q[i][1])
        idx = []
        err = 0.0
        for k in range(n):
            ex = c * Q[k][0] - s * Q[k][1] + tx - P[k][0]
            ey = s * Q[k][0] + c * Q[k][1] + ty - P[k][1]
            e = ex * ex + ey * ey
            if e <= th2:
                idx.append(k)
                err += e
        if len(idx) > len(best_idx) or (len(idx) == len(best_idx) and err < best_err):
            best_idx = idx
            best_err = err
            best_th = (theta, tx, ty)

    if len(best_idx) < min(2, n):
        return fail

    theta, tx, ty = _fit_from_pairs(P, Q, best_idx)
    c, s = math.cos(theta), math.sin(theta)
    inliers = []
    errs = []
    for k in range(n):
        ex = c * Q[k][0] - s * Q[k][1] + tx - P[k][0]
        ey = s * Q[k][0] + c * Q[k][1] + ty - P[k][1]
        e = ex * ex + ey * ey
        if e <= th2:
            inliers.append(k)
            errs.append(e)
    if len(inliers) < min_inliers:
        return fail

    # optional final refine on the re-evaluated inlier set
    theta, tx, ty = _fit_from_pairs(P, Q, inliers)
    rms = math.sqrt(sum(errs) / max(1, len(errs)))
    return dict(ok=True, theta=theta, tx=tx, ty=ty,
                inliers=len(inliers), rms=rms)


def compose_planar_pose(pose, delta):
    """Compose world planar pose (x, y, yaw) with body-relative delta.

    ``delta`` maps current body coords into previous body coords:
    ``P_prev = R(theta) Q_cur + (tx, ty)``; for the robot origin (Q=0),
    the current origin in previous base frame is exactly (tx, ty).
    """
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    tx, ty = delta['tx'], delta['ty']
    nx = x + c * tx - s * ty
    ny = y + s * tx + c * ty
    nyaw = wrap_pi(yaw + delta['theta'])
    return nx, ny, nyaw
