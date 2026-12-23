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
    ap.add_argument("--map-dir", default="",
                    help="可选: 同时写 <map_dir>/reflectors.yaml, 供运行时按地图加载")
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
    if args.map_dir:
        # 多楼层: 反光贴坐标只属于这张地图, 必须跟地图目录走.
        map_dir = args.map_dir.rstrip("/")
        if not os.path.isdir(map_dir):
            raise SystemExit("map-dir does not exist: %s" % map_dir)
        map_out = os.path.join(map_dir, "reflectors.yaml")
        try:
            import yaml
            with open(map_out, "w", encoding="utf-8") as f:
                yaml.safe_dump({"map_id": os.path.basename(map_dir),
                                "landmarks": lms}, f,
                               allow_unicode=True, sort_keys=False)
        except Exception:
            import shutil
            shutil.copyfile(out, map_out)
        print("map reflectors -> %s (map_id=%s)" %
              (map_out, os.path.basename(map_dir)))
    for lm in lms:
        print("  %-16s x=%9.3f y=%9.3f n=%3d spread=%.3f ok=%s"
              % (lm["key"], lm["x"], lm["y"], lm["n"], lm["sigma_xy"], lm["spread_ok"]))


if __name__ == "__main__":
    main()
