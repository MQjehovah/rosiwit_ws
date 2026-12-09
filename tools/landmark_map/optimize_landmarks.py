# -*- coding: utf-8 -*-
"""第 2 层：pose-landmark 联合优化（2D Gauss-Newton + Huber）。

输入
  observations.jsonl  关键帧(body)系观测
  poses.csv           建图关键帧位姿（初值，也用作相邻帧里程计测量）

输出
  poses_optimized.csv / landmarks_optimized.yaml

因子
  1. 相邻关键帧里程计因子：用输入位姿算出的相对位姿，sigma 可配。
  2. 每条观测一个 landmark 因子：p_map = T_i * p_body，Huber 稳健。
  3. 可选回环边 loop_closures=(kf_a, kf_b, dx, dy, dyaw)（a 系）。

第一个位姿固定为 gauge；landmark 无先验，完全由观测约束。

注意：纯链式里程计 + 少量 landmark 不能消除沿廊漂移（链本身是刚性的），
必须有回环或沿廊分布足够多的 landmark。把观测当因子进图的真正收益在
"回环/多会话/多传感器" 一起进图时体现。
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from landmark_observations import (Pose, dump_landmarks, read_observations,
                                   read_poses_csv, write_poses_csv)


def wrap(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _accumulate(H, g, r, blocks, w=1.0):
    """累加一个残差块的 normal equations。

    blocks: [(offset, J)]，J 形状 (len(r), k)。
    已经是 sqrt(weight) 缩放过的残差/雅可比，w 通常为 1。
    """
    for o1, J1 in blocks:
        k1 = J1.shape[1]
        g[o1:o1 + k1] += w * (J1.T @ r)
        for o2, J2 in blocks:
            k2 = J2.shape[1]
            H[o1:o1 + k1, o2:o2 + k2] += w * (J1.T @ J2)


def _row_scale(r, Js, wvec):
    sw = np.sqrt(np.asarray(wvec, dtype=float))
    return r * sw, [J * sw[:, None] for J in Js]


def optimize(obs, poses, sigma_odom_xy=0.02, sigma_odom_yaw=0.005,
             sigma_lm=0.05, huber=0.30, iters=30, loop_closures=(),
             verbose=True):
    kfs = sorted(poses)
    if not kfs:
        return poses, [], 0.0
    idx = {k: i for i, k in enumerate(kfs)}
    items = [o for o in obs if o.kf in idx]
    keys = sorted({o.key for o in items})
    N, M = len(kfs), len(keys)
    if M == 0:
        return poses, [], 0.0

    key_idx = {k: i for i, k in enumerate(keys)}
    dim = 3 * (N - 1) + 2 * M

    def pose_at(x, i):
        if i == 0:
            p = poses[kfs[0]]
            return p.x, p.y, p.yaw
        b = 3 * (i - 1)
        return x[b], x[b + 1], x[b + 2]

    def lm_at(x, j):
        b = 3 * (N - 1) + 2 * j
        return x[b], x[b + 1]

    def pose_block(i):
        if i == 0:
            return None
        return 3 * (i - 1)

    def lm_block(j):
        return 3 * (N - 1) + 2 * j

    # --- 初值 ---
    x = np.zeros(dim)
    for i in range(1, N):
        p = poses[kfs[i]]
        b = 3 * (i - 1)
        x[b], x[b + 1], x[b + 2] = p.x, p.y, p.yaw
    acc = np.zeros((M, 2))
    cnt = np.zeros(M)
    for o in items:
        p = poses[o.kf]
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        acc[key_idx[o.key], 0] += c * o.x - s * o.y + p.x
        acc[key_idx[o.key], 1] += s * o.x + c * o.y + p.y
        cnt[key_idx[o.key]] += 1
    for j in range(M):
        b = lm_block(j)
        x[b], x[b + 1] = acc[j] / max(cnt[j], 1.0)

    # --- 里程计测量（相邻关键帧，用输入位姿的相对位姿） ---
    edges = []
    for i in range(N - 1):
        a, b = poses[kfs[i]], poses[kfs[i + 1]]
        dx, dy = b.x - a.x, b.y - a.y
        c, s = math.cos(a.yaw), math.sin(a.yaw)
        edges.append((i, i + 1, c * dx + s * dy, -s * dx + c * dy,
                      wrap(b.yaw - a.yaw)))
    for (ka, kb, mdx, mdy, mdyaw) in loop_closures:
        if ka in idx and kb in idx:
            edges.append((idx[ka], idx[kb], mdx, mdy, mdyaw))

    w_xy = 1.0 / (sigma_odom_xy ** 2)
    w_yaw = 1.0 / (sigma_odom_yaw ** 2)
    w_l = 1.0 / (sigma_lm ** 2)

    cost = 0.0
    for it in range(iters):
        H = np.zeros((dim, dim))
        g = np.zeros(dim)
        cost = 0.0

        # 里程计因子
        for (i, j, mdx, mdy, mdyaw) in edges:
            xi, yi, yi_ = pose_at(x, i)
            xj, yj, yj_ = pose_at(x, j)
            c, s = math.cos(yi_), math.sin(yi_)
            dx, dy = xj - xi, yj - yi
            r = np.array([c * dx + s * dy - mdx,
                          -s * dx + c * dy - mdy,
                          wrap(yj_ - yi_ - mdyaw)])
            Ji = np.zeros((3, 3))
            Ji[0] = (-c, -s, -s * dx + c * dy)
            Ji[1] = (s, -c, -c * dx - s * dy)
            Ji[2] = (0.0, 0.0, -1.0)
            Jj = np.zeros((3, 3))
            Jj[0] = (c, s, 0.0)
            Jj[1] = (-s, c, 0.0)
            Jj[2] = (0.0, 0.0, 1.0)
            blocks = []
            bi, bj = pose_block(i), pose_block(j)
            if bi is not None:
                blocks.append((bi, Ji))
            if bj is not None:
                blocks.append((bj, Jj))
            if not blocks:
                continue
            r2, Js = _row_scale(r, [J for _, J in blocks], (w_xy, w_xy, w_yaw))
            _accumulate(H, g, r2, [(off, J) for (off, _), J in zip(blocks, Js)])
            cost += w_xy * (r[0] ** 2 + r[1] ** 2) + w_yaw * r[2] ** 2

        # landmark 因子
        for o in items:
            i = idx[o.kf]
            xi, yi, yi_ = pose_at(x, i)
            c, s = math.cos(yi_), math.sin(yi_)
            j = key_idx[o.key]
            Lx, Ly = lm_at(x, j)
            px = c * o.x - s * o.y + xi
            py = s * o.x + c * o.y + yi
            r = np.array([px - Lx, py - Ly])
            rn = float(np.hypot(r[0], r[1]))
            wx = w_l if huber <= 0.0 or rn <= huber else w_l * (huber / rn)
            Ji = np.zeros((2, 3))
            Ji[0] = (1.0, 0.0, -s * o.x - c * o.y)
            Ji[1] = (0.0, 1.0, c * o.x - s * o.y)
            Jl = np.array([[-1.0, 0.0], [0.0, -1.0]])
            blocks = [(lm_block(j), Jl)]
            bi = pose_block(i)
            if bi is not None:
                blocks.insert(0, (bi, Ji))
            _accumulate(H, g, r, blocks, w=wx)
            cost += wx * float(r @ r)

        # 阻尼牛顿
        lam = 1e-6
        try:
            dx = -np.linalg.solve(H + lam * np.eye(dim), g)
        except np.linalg.LinAlgError:
            break
        x = x + dx
        if verbose and (it % 5 == 0 or it == iters - 1):
            print("  iter %2d cost %.6f  |dx| %.3e" % (it, cost, float(np.linalg.norm(dx))))
        if float(np.linalg.norm(dx)) < 1e-9:
            break

    out_poses = {}
    for i, k in enumerate(kfs):
        xi, yi, yi_ = pose_at(x, i)
        out_poses[k] = Pose(k, poses[k].t, float(xi), float(yi), float(yi_),
                            poses[k].session)

    # 最终 cost 必须在**最终解**上算一遍 (循环里的 cost 是更新前的, 只能看趋势)
    cost = 0.0
    for (i, j, mdx, mdy, mdyaw) in edges:
        xi, yi, yi_ = pose_at(x, i)
        xj, yj, yj_ = pose_at(x, j)
        c, s = math.cos(yi_), math.sin(yi_)
        dx, dy = xj - xi, yj - yi
        r0 = c * dx + s * dy - mdx
        r1 = -s * dx + c * dy - mdy
        r2 = wrap(yj_ - yi_ - mdyaw)
        cost += w_xy * (r0 * r0 + r1 * r1) + w_yaw * r2 * r2
    for o in items:
        i = idx[o.kf]
        xi, yi, yi_ = pose_at(x, i)
        c, s = math.cos(yi_), math.sin(yi_)
        Lx, Ly = lm_at(x, key_idx[o.key])
        px = c * o.x - s * o.y + xi
        py = s * o.x + c * o.y + yi
        rn = math.hypot(px - Lx, py - Ly)
        wx = w_l if huber <= 0.0 or rn <= huber else w_l * (huber / rn)
        cost += wx * (rn * rn)
    lms = []
    for j, key in enumerate(keys):
        Lx, Ly = lm_at(x, j)
        sel = [o for o in items if o.key == key]
        if sel:
            mx = np.mean([o.x for o in sel])
            my = np.mean([o.y for o in sel])
            spread = float(np.mean([math.hypot(o.x - mx, o.y - my) for o in sel]))
        else:
            spread = 0.0
        lms.append(dict(type=sel[0].type if sel else "reflector", key=key,
                        x=round(float(Lx), 4), y=round(float(Ly), 4),
                        n=len(sel), sessions=sorted({o.session for o in sel}),
                        sigma_xy=round(spread, 4), sigma_major=round(spread, 4),
                        spread_ok=True, kfs=[]))
    return out_poses, lms, cost


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("outdir")
    ap.add_argument("--sigma-odom", type=float, default=0.02)
    ap.add_argument("--sigma-odom-yaw", type=float, default=0.005)
    ap.add_argument("--sigma-lm", type=float, default=0.05)
    ap.add_argument("--huber", type=float, default=0.30)
    ap.add_argument("--iters", type=int, default=30)
    args = ap.parse_args()

    obs = read_observations(os.path.join(args.outdir, "observations.jsonl"))
    poses = read_poses_csv(os.path.join(args.outdir, "poses.csv"))
    print("input: %d obs, %d kf, %d landmarks"
          % (len(obs), len(poses), len({o.key for o in obs})))

    out_poses, lms, cost = optimize(
        obs, poses, sigma_odom_xy=args.sigma_odom,
        sigma_odom_yaw=args.sigma_odom_yaw, sigma_lm=args.sigma_lm,
        huber=args.huber, iters=args.iters)

    write_poses_csv(os.path.join(args.outdir, "poses_optimized.csv"),
                    [out_poses[k] for k in sorted(out_poses)])
    dump_landmarks(lms, os.path.join(args.outdir, "landmarks_optimized.yaml"))

    dmax = 0.0
    for k, p in out_poses.items():
        q = poses[k]
        dmax = max(dmax, math.hypot(p.x - q.x, p.y - q.y))
    print("final cost %.6f  max pose shift %.4f m" % (cost, dmax))
    for lm in lms:
        print("  %-18s x=%9.3f y=%9.3f n=%d spread=%.3f"
              % (lm["key"], lm["x"], lm["y"], lm["n"], lm["sigma_xy"]))


if __name__ == "__main__":
    main()
