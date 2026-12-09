# -*- coding: utf-8 -*-
"""观测账本 -> landmark 地图（第 1 层后处理）。

用法:
  python build_from_obs.py <outdir> [--shift dx,dy]

--shift 模拟"后端优化后位姿变了"：所有关键帧位姿平移 dx,dy，
landmark 坐标应从观测 + 新位姿重算，跟着平移；观测本身不变。
"""
from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from landmark_observations import (build_landmarks, dump_landmarks,
                                   read_observations, read_poses_csv)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("outdir")
    ap.add_argument("--shift", default="0,0")
    ap.add_argument("--min-obs", type=int, default=3)
    args = ap.parse_args()
    dx, dy = [float(x) for x in args.shift.split(",")]

    obs = read_observations(os.path.join(args.outdir, "observations.jsonl"))
    poses = read_poses_csv(os.path.join(args.outdir, "poses.csv"))
    if dx or dy:
        for p in poses.values():
            p.x += dx
            p.y += dy

    lms = build_landmarks(obs, poses, min_obs=args.min_obs)
    out = os.path.join(args.outdir, "landmarks.yaml")
    dump_landmarks(lms, out)
    print("landmarks", len(lms), "->", out)
    for lm in lms:
        print("  %-16s x=%9.3f y=%9.3f n=%3d spread=%.3f ok=%s"
              % (lm["key"], lm["x"], lm["y"], lm["n"], lm["sigma_xy"], lm["spread_ok"]))


if __name__ == "__main__":
    main()
