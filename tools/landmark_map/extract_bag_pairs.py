# -*- coding: utf-8 -*-
"""从 rosbag 里抽反光贴成对观测 -> observations.jsonl + poses.csv（第 1 层 demo）。

只做 A-1(10cm) / B-2(40cm) 两对（这两对在 12-07 包里能分开）。
观测存 keyframe(body) 系；map 坐标由后处理按位姿现算。
"""
from __future__ import annotations

import argparse
import math
import os
import struct
import sys
from collections import defaultdict

import lz4.frame
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from landmark_observations import (Observation, Pose, map_to_body,
                                   write_observations, write_poses_csv)

LIB = dict(x=0.512, y=0.0, z=0.952, roll=42.112, pitch=1.444, yaw=89.927)
EX, EY, DX, DY = -200.0, -175.0, 0.85, 0.527
LINK = 0.06
T_INT = 70.0
PAIRS = {
    "A-1": dict(code=0.10, tol=0.035, cx=-108.90, cy=-113.08),
    "B-2": dict(code=0.40, tol=0.07, cx=-141.52, cy=-150.47),
}


def rpy(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


R = rpy(*[math.radians(LIB[k]) for k in ("roll", "pitch", "yaw")])
T = np.array([LIB["x"], LIB["y"], LIB["z"]])


def rh(buf):
    d = {}
    i = 0
    while i < len(buf):
        n = struct.unpack_from("<I", buf, i)[0]
        i += 4
        f = buf[i:i + n]
        i += n
        k, _, v = f.partition(b"=")
        d[k.decode()] = v
    return d


def parse_pc(d):
    off = 12
    ln = struct.unpack_from("<I", d, off)[0]
    off += 4 + ln
    h, w = struct.unpack_from("<II", d, off)
    off += 8
    nf = struct.unpack_from("<I", d, off)[0]
    off += 4
    fields = {}
    for _ in range(nf):
        nl = struct.unpack_from("<I", d, off)[0]
        off += 4
        name = d[off:off + nl].decode()
        off += nl
        fo = struct.unpack_from("<I", d, off)[0]
        off += 4 + 5
        fields[name] = fo
    off += 1
    ps, _ = struct.unpack_from("<II", d, off)
    off += 8
    dl = struct.unpack_from("<I", d, off)[0]
    off += 4
    arr = np.frombuffer(d[off:off + w * h * ps], dtype=np.uint8).reshape(-1, ps)
    def f32(n):
        o = fields[n]
        return arr[:, o:o + 4].copy().view("<f4").ravel().astype(np.float64)
    return np.stack([f32("x"), f32("y"), f32("z")], axis=1), f32("intensity")


def parse_pose(d):
    off = 12
    ln = struct.unpack_from("<I", d, off)[0]
    off += 4 + ln
    px, py, pz = struct.unpack_from("<3d", d, off)
    off += 24
    qx, qy, qz, qw = struct.unpack_from("<4d", d, off)
    return px, py, math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def clusters(pts):
    n = len(pts)
    if n < 3:
        return []
    parent = list(range(n))
    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    cells = defaultdict(list)
    for i, p in enumerate(pts):
        cells[(int(p[0] // LINK), int(p[1] // LINK), int(p[2] // LINK))].append(i)
    for k, ids in cells.items():
        for ax in (-1, 0, 1):
            for ay in (-1, 0, 1):
                for az in (-1, 0, 1):
                    o = cells.get((k[0] + ax, k[1] + ay, k[2] + az))
                    if not o or o is ids:
                        continue
                    if (ax, ay, az) <= (0, 0, 0):
                        continue
                    for i in ids:
                        for j in o:
                            if ((pts[i, 0] - pts[j, 0]) ** 2 + (pts[i, 1] - pts[j, 1]) ** 2
                                    + (pts[i, 2] - pts[j, 2]) ** 2) <= LINK * LINK:
                                ri, rj = find(i), find(j)
                                if ri != rj:
                                    parent[ri] = rj
    g = defaultdict(list)
    for i in range(n):
        g[find(i)].append(i)
    return [pts[v].mean(axis=0) for v in g.values() if 3 <= len(v) <= 300]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("outdir")
    args = ap.parse_args()

    conns = {}
    poses = []
    obs = []
    kf_poses = {}
    kf = 0
    with open(args.bag, "rb") as f:
        f.readline()
        while True:
            lb = f.read(4)
            if len(lb) < 4:
                break
            hl = struct.unpack("<I", lb)[0]
            h = rh(f.read(hl))
            dl = struct.unpack("<I", f.read(4))[0]
            data = f.read(dl)
            op = h.get("op", b"\0")[0]
            if op == 7:
                if "conn" in h:
                    conns[struct.unpack("<I", h["conn"])[0]] = h.get("topic", b"").decode()
                continue
            if op != 5:
                continue
            buf = lz4.frame.decompress(data) if h.get("compression", b"none") == b"lz4" else data
            i = 0
            while i + 4 <= len(buf):
                lh = struct.unpack_from("<I", buf, i)[0]
                i += 4
                if lh <= 0 or i + lh + 4 > len(buf):
                    break
                hh = rh(buf[i:i + lh])
                i += lh
                ld = struct.unpack_from("<I", buf, i)[0]
                i += 4
                if i + ld > len(buf):
                    break
                d = buf[i:i + ld]
                i += ld
                o = hh.get("op", b"\0")[0]
                if o == 7 and "conn" in hh:
                    conns[struct.unpack("<I", hh["conn"])[0]] = hh.get("topic", b"").decode()
                    continue
                if o != 2:
                    continue
                top = conns.get(struct.unpack("<I", hh["conn"])[0], "")
                if top == "/curr_localization_pose":
                    px, py, yaw = parse_pose(d)
                    sec, nsec = struct.unpack_from("<II", d, 4)
                    poses.append(Pose(0, sec + nsec * 1e-9, px, py, yaw))
                    continue
                if top != "/vanjee_points722" or not poses:
                    continue
                sec, nsec = struct.unpack_from("<II", d, 4)
                ts = sec + nsec * 1e-9
                p = min(poses[-400:], key=lambda q: abs(q.t - ts))
                if abs(p.t - ts) > 0.1:
                    continue
                kf += 1
                p = Pose(kf, ts, p.x, p.y, p.yaw, "bag14004361")
                kf_poses[kf] = p
                px, py, yaw = p.x, p.y, p.yaw
                near = [name for name, cfg in PAIRS.items()
                        if (px - cfg["cx"]) ** 2 + (py - cfg["cy"]) ** 2 < 144]
                if not near:
                    continue
                xyz, inten = parse_pc(d)
                rng = np.linalg.norm(xyz, axis=1)
                m = (rng > 0.3) & (inten >= T_INT)
                if not m.any():
                    continue
                cents = clusters(xyz[m])
                if not cents:
                    continue
                b = np.array(cents).dot(R.T) + T
                c, s = math.cos(yaw), math.sin(yaw)
                mx = c * b[:, 0] - s * b[:, 1] + px
                my = s * b[:, 0] + c * b[:, 1] + py
                ss = (mx - EX) * DX + (my - EY) * DY
                dd = -(mx - EX) * DY + (my - EY) * DX
                for name in near:
                    cfg = PAIRS[name]
                    sel = (mx - cfg["cx"]) ** 2 + (my - cfg["cy"]) ** 2 < 0.81
                    idx = np.where(sel)[0]
                    if len(idx) < 2:
                        continue
                    best = None
                    for a in range(len(idx)):
                        for b2 in range(a + 1, len(idx)):
                            sep = math.hypot(mx[idx[a]] - mx[idx[b2]], my[idx[a]] - my[idx[b2]])
                            if abs(sep - cfg["code"]) > cfg["tol"]:
                                continue
                            if abs(dd[idx[a]] - dd[idx[b2]]) > 0.12:
                                continue
                            sc = abs(sep - cfg["code"])
                            if best is None or sc < best[0]:
                                best = (sc, idx[a], idx[b2])
                    if best is None:
                        continue
                    _, ia, ib = best
                    if ss[ia] > ss[ib]:
                        ia, ib = ib, ia
                    for member, ii in (("A", ia), ("B", ib)):
                        bx, by = map_to_body(mx[ii], my[ii], p)
                        obs.append(Observation(
                            session="bag14004361", kf=kf, t=ts, type="reflector",
                            key="%s:%.2f:%s" % (name, cfg["code"], member),
                            x=float(bx), y=float(by), z=float(b[ii, 2]),
                            sigma_xy=0.05, sigma_z=0.10,
                            meta=dict(range=float(np.linalg.norm(b[ii])), sep=float(
                                math.hypot(mx[ia] - mx[ib], my[ia] - my[ib]))),
                        ))

    # 只保留被观测引用到的位姿
    used = set(o.kf for o in obs)
    print("obs", len(obs), "kfs", len(used))
    write_poses_csv(args.outdir + "/poses.csv", [kf_poses[k] for k in sorted(used)])
    n = write_observations(args.outdir + "/observations.jsonl", obs)
    print("wrote observations", n)


if __name__ == "__main__":
    main()
