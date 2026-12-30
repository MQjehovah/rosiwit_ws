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


def mei_undistort_normalized(u, v, K, dist):
    """Pixel -> undistorted normalized image point using MEI radial-tangential model.

    K = (fx, fy, cx, cy), dist = [k1, k2, p1, p2] (skew is assumed zero, which
    matches the frozen fisheye calibration).
    """
    fx, fy, cx, cy = [float(x) for x in K]
    if len(dist) < 4:
        return None
    k1, k2, p1, p2 = [float(x) for x in dist[:4]]
    if fx <= 0.0 or fy <= 0.0:
        return None
    u = float(u)
    v = float(v)
    if not (_finite(u) and _finite(v)):
        return None
    xd = (u - cx) / fx
    yd = (v - cy) / fy
    x = xd
    y = yd
    residual = 1e9
    for _ in range(50):
        r2 = x * x + y * y
        radial = 1.0 + k1 * r2 + k2 * r2 * r2
        x_hat = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
        y_hat = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
        ex = xd - x_hat
        ey = yd - y_hat
        residual = max(abs(ex), abs(ey))
        if residual < 1e-13:
            break
        drad_dx = 2.0 * k1 * x + 4.0 * k2 * r2 * x
        drad_dy = 2.0 * k1 * y + 4.0 * k2 * r2 * y
        j11 = radial + x * drad_dx + 2.0 * p1 * y + 6.0 * p2 * x
        j12 = x * drad_dy + 2.0 * p1 * x + 2.0 * p2 * y
        j21 = y * drad_dx + 2.0 * p1 * x + 2.0 * p2 * y
        j22 = radial + y * drad_dy + 6.0 * p1 * y + 2.0 * p2 * x
        det = j11 * j22 - j12 * j21
        if not _finite(det) or abs(det) < 1e-14:
            return None
        x += (j22 * ex - j12 * ey) / det
        y += (-j21 * ex + j11 * ey) / det
        if not (_finite(x) and _finite(y)):
            return None
    if residual > 1e-7:
        return None
    return (x, y)


def mei_unproject_ray(uv, K, xi, dist):
    """Pixel -> unit ray in camera optical frame, or None on invalid input."""
    mx_my = mei_undistort_normalized(uv[0], uv[1], K, dist)
    if mx_my is None:
        return None
    mx, my = mx_my
    q = mx * mx + my * my
    a = 1.0 - xi * xi
    z = 1.0
    if abs(xi) >= 1e-9:
        if a <= 1e-12:
            return None
        s = 1.0 + q * a
        if s < 0.0:
            return None
        z = (1.0 - xi * math.sqrt(s)) / a
    n = math.sqrt(mx * mx + my * my + z * z)
    if n < 1e-12 or not _finite(n):
        return None
    return (mx / n, my / n, z / n)


def mei_project_ray(p_cam, K, xi, dist):
    """Camera-frame 3D point -> pixel using MEI model, or None if behind/outside."""
    px, py, pz = float(p_cam[0]), float(p_cam[1]), float(p_cam[2])
    if not (_finite(px) and _finite(py) and _finite(pz)):
        return None
    r = math.sqrt(px * px + py * py + pz * pz)
    if r < 1e-12:
        return None
    denom = pz + xi * r
    if not _finite(denom) or denom <= 1e-9:
        return None
    mx = px / denom
    my = py / denom
    fx, fy, cx, cy = [float(x) for x in K]
    if len(dist) < 4:
        return None
    k1, k2, p1, p2 = [float(x) for x in dist[:4]]
    r2 = mx * mx + my * my
    radial = 1.0 + k1 * r2 + k2 * r2 * r2
    xd = mx * radial + 2.0 * p1 * mx * my + p2 * (r2 + 2.0 * mx * mx)
    yd = my * radial + p1 * (r2 + 2.0 * my * my) + 2.0 * p2 * mx * my
    u = fx * xd + cx
    v = fy * yd + cy
    if not (_finite(u) and _finite(v)):
        return None
    return (u, v)


def backproject_mei_to_plane(uvs, K, xi, dist, R_bc, t_bc, plane_z,
                             min_range=0.5, max_range=12.0):
    """Project fisheye pixels onto a horizontal plane z=plane_z in base frame.

    R_bc/t_bc describe base <- camera optical transform. Returns one entry per
    input pixel: (x, y) on the plane or None if the ray is invalid/out of range.
    """
    if len(t_bc) < 3 or len(R_bc) < 3:
        return [None for _ in uvs]
    out = []
    tx, ty, tz = float(t_bc[0]), float(t_bc[1]), float(t_bc[2])
    pz = float(plane_z)
    for uv in uvs:
        ray = mei_unproject_ray(uv, K, xi, dist)
        if ray is None:
            out.append(None)
            continue
        rx = R_bc[0][0] * ray[0] + R_bc[0][1] * ray[1] + R_bc[0][2] * ray[2]
        ry = R_bc[1][0] * ray[0] + R_bc[1][1] * ray[1] + R_bc[1][2] * ray[2]
        rz = R_bc[2][0] * ray[0] + R_bc[2][1] * ray[1] + R_bc[2][2] * ray[2]
        if not (_finite(rx) and _finite(ry) and _finite(rz)) or abs(rz) < 1e-6:
            out.append(None)
            continue
        s = (pz - tz) / rz
        if not _finite(s) or s <= 0.0 or s < min_range or s > max_range:
            out.append(None)
            continue
        px = tx + s * rx
        py = ty + s * ry
        if not (_finite(px) and _finite(py)):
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
