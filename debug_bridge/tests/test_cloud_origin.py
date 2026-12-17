import os
import struct
import sys
import zlib

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import debug_bridge as db  # noqa: E402


def _decode_cloud(frame_bytes):
    env = db.pb_decode(frame_bytes)
    cloud = db.pb_decode(env[3])
    count = int(cloud.get(2, 0))
    body = zlib.decompress(cloud[5])
    vals = struct.unpack("<%dh" % (count * 3), body)
    ox = float(cloud.get(11, 0.0))
    oy = float(cloud.get(12, 0.0))
    oz = float(cloud.get(13, 0.0))
    pts = [
        (vals[i * 3] / 100.0 + ox, vals[i * 3 + 1] / 100.0 + oy, vals[i * 3 + 2] / 100.0 + oz)
        for i in range(count)
    ]
    return pts, cloud


def test_encode_cloud_roundtrips_coordinates_beyond_int16_range():
    # 14004361 走廊地图 y 范围到 -517m; int16 厘米只能表示 ±327.67m.
    # 旧实现把 y < -327.67m 的点全部 clip 到 y=-327.68 一条线上.
    pts = np.array(
        [
            [-216.54, -517.00, -4.76],
            [-150.00, -394.00, 1.00],
            [56.51, 35.57, 13.45],
        ],
        dtype=np.float64,
    )
    data = {"points": pts, "has_intensity": False, "frame": "map", "stamp": 0.0}
    frame = db.encode_cloud("/slam/debug/overlay_map", data, 0.0, 0)
    got, cloud = _decode_cloud(frame)
    assert cloud.get(2) == 3
    for expect, actual in zip(pts, got):
        for a, b in zip(expect, actual):
            assert abs(a - b) <= 0.011


def test_voxelize_max_points_samples_uniformly_instead_of_cutting_tail():
    # 397k 点 overlay + HMI max=300000: 旧实现 out[:300000] 直接把尾部点丢掉,
    # 空间上整块缺失; 应改为按步长均匀抽稀, 保留全图覆盖.
    pts = np.zeros((1000, 3), dtype=np.float64)
    pts[:, 0] = np.arange(1000, dtype=np.float64)
    out = db.voxelize(pts, 0.5, 100)
    assert len(out) == 100
    assert out[-1, 0] > 900  # 旧实现只保留 x=0..99 -> "截取" 前 10%
