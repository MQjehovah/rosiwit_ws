# -*- coding: utf-8 -*-
"""反光贴/二维码观测账本 + 后处理（第 1 层）。

核心约定:
  建图时只记录 **关键帧系** 下的观测 (p_body)，不写死 map 坐标；
  后处理时用 **优化后的关键帧位姿** 把观测变到 map，得到 landmark 坐标。
  位姿变了，重新 build 一次即可，坐标自动跟着变。

不依赖 ROS，可离线跑；ROS 节点只负责往 JSONL 里写 Observation。
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Tuple


@dataclass
class Pose:
    kf: int
    t: float
    x: float
    y: float
    yaw: float
    session: str = ""


@dataclass
class Observation:
    session: str
    kf: int
    t: float
    type: str            # reflector | qr
    key: str             # 反光贴: 对编码+成员(A/B); 二维码: payload
    x: float             # keyframe(body) 系
    y: float
    z: float
    sigma_xy: float = 0.05
    sigma_z: float = 0.10
    meta: dict = field(default_factory=dict)


def body_to_map(x: float, y: float, p: Pose) -> Tuple[float, float]:
    c, s = math.cos(p.yaw), math.sin(p.yaw)
    return (c * x - s * y + p.x, s * x + c * y + p.y)


def map_to_body(x: float, y: float, p: Pose) -> Tuple[float, float]:
    c, s = math.cos(p.yaw), math.sin(p.yaw)
    dx, dy = x - p.x, y - p.y
    return (c * dx + s * dy, -s * dx + c * dy)


def write_observations(path: str, obs: Iterable[Observation]) -> int:
    n = 0
    with open(path, "w", encoding="utf-8") as f:
        for o in obs:
            f.write(json.dumps(o.__dict__, ensure_ascii=False, sort_keys=True) + "\n")
            n += 1
    return n


def read_observations(path: str) -> List[Observation]:
    out: List[Observation] = []
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            d = json.loads(line)
            out.append(Observation(**d))
    return out


def write_poses_csv(path: str, poses: Iterable[Pose]) -> int:
    n = 0
    with open(path, "w", encoding="utf-8", newline="") as f:
        f.write("kf,t,x,y,yaw,session\n")
        for p in poses:
            f.write("%d,%.6f,%.4f,%.4f,%.6f,%s\n" % (p.kf, p.t, p.x, p.y, p.yaw, p.session))
            n += 1
    return n


def read_poses_csv(path: str) -> Dict[int, Pose]:
    out: Dict[int, Pose] = {}
    with open(path, "r", encoding="utf-8") as f:
        header = f.readline()
        for line in f:
            parts = line.strip().split(",")
            if len(parts) < 5:
                continue
            p = Pose(int(parts[0]), float(parts[1]), float(parts[2]), float(parts[3]),
                     float(parts[4]), parts[5] if len(parts) > 5 else "")
            out[p.kf] = p
    return out


def _median(vals: List[float]) -> float:
    v = sorted(vals)
    n = len(v)
    if n == 0:
        return 0.0
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def build_landmarks(
    obs: Iterable[Observation],
    poses: Dict[int, Pose],
    min_obs: int = 3,
    huber_scale: float = 0.15,
    max_spread: float = 0.5,
) -> List[dict]:
    """按 (type,key) 聚合观测：body->map（当前位姿）→ Huber 稳健中心。

    位姿变了就再调用一次；坐标是派生量，不落死在观测里。
    """
    groups: Dict[Tuple[str, str], List[Observation]] = {}
    for o in obs:
        groups.setdefault((o.type, o.key), []).append(o)

    out: List[dict] = []
    for (typ, key), items in groups.items():
        pts = []
        for o in items:
            p = poses.get(o.kf)
            if p is None:
                continue
            mx, my = body_to_map(o.x, o.y, p)
            pts.append((mx, my, o))
        if len(pts) < min_obs:
            continue
        mx0 = _median([p[0] for p in pts])
        my0 = _median([p[1] for p in pts])
        wsum = 0.0
        sx = sy = 0.0
        for mx, my, o in pts:
            d = math.hypot(mx - mx0, my - my0)
            w = 1.0 if d <= huber_scale else huber_scale / max(d, 1e-9)
            wsum += w
            sx += w * mx
            sy += w * my
        cx, cy = sx / wsum, sy / wsum
        vxx = vyy = vxy = 0.0
        for mx, my, o in pts:
            d = math.hypot(mx - cx, my - cy)
            w = 1.0 if d <= huber_scale else huber_scale / max(d, 1e-9)
            vxx += w * (mx - cx) ** 2
            vyy += w * (my - cy) ** 2
            vxy += w * (mx - cx) * (my - cy)
        vxx /= wsum
        vyy /= wsum
        vxy /= wsum
        spread = math.sqrt(max(0.0, vxx + vyy))
        out.append(dict(
            type=typ, key=key, x=round(cx, 4), y=round(cy, 4),
            n=len(pts), sessions=sorted(set(o.session for _, _, o in pts)),
            sigma_xy=round(spread, 4),
            sigma_major=round(math.sqrt(max(vxx, vyy)), 4),
            spread_ok=spread <= max_spread,
            kfs=sorted(set(o.kf for _, _, o in pts))[:20],
        ))
    out.sort(key=lambda d: (d["type"], d["key"]))
    return out


def dump_landmarks(landmarks: List[dict], path: str) -> None:
    try:
        import yaml  # type: ignore
        with open(path, "w", encoding="utf-8") as f:
            yaml.safe_dump({"landmarks": landmarks}, f, allow_unicode=True, sort_keys=False)
    except Exception:
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"landmarks": landmarks}, f, ensure_ascii=False, indent=1)
