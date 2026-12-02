# debug_bridge/tests/test_capture_budget.py
#
# 2026-12-02 现场: 抓帧(REQUEST, max_points=0 不限)在地图大时会产生几 MB 的单帧;
# TCP 是顺序的, 这一帧写进发送缓冲后, tf/位姿等所有流都排在它后面 -> "抓帧时其它数据全停".
# 修法: 单帧尺寸预算 -> 超限的点云逐级降采样重编.
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import debug_bridge as db  # noqa: E402


def test_cloud_reencoded_coarser_until_within_budget(monkeypatch):
    calls = []

    def fake_encode(stream, data, sub):
        v = sub.get("voxel") or 0.05
        size = int(400000.0 * (0.05 / v) ** 2)   # 点数 ~ 1/v^2
        calls.append((v, size))
        return b"x" * size

    monkeypatch.setattr(db, "encode_topic_frame", fake_encode)
    data = {"kind": db.KIND_CLOUD, "points": [], "recv": 0.0}
    frame, voxel = db.encode_within_budget("/global_map", data, 0.05, 0, 200000)
    assert frame is not None and len(frame) <= 200000
    assert voxel > 0.05, "应逐级降采样"
    assert calls[-1][0] == voxel


def test_small_cloud_is_not_downsampled(monkeypatch):
    monkeypatch.setattr(db, "encode_topic_frame", lambda s, d, sub: b"y" * 1000)
    data = {"kind": db.KIND_CLOUD, "points": [], "recv": 0.0}
    frame, voxel = db.encode_within_budget("/scan", data, 0.05, 0, 200000)
    assert len(frame) == 1000
    assert voxel == 0.05


def test_grid_over_budget_is_returned_as_is(monkeypatch):
    # 栅格不能靠 voxel 降采样, 超预算就原样返回, 由 send_topic 的硬上限决定丢/发
    monkeypatch.setattr(db, "encode_topic_frame", lambda s, d, sub: b"z" * 900000)
    data = {"kind": db.KIND_GRID, "data": [], "recv": 0.0}
    frame, voxel = db.encode_within_budget("/map", data, 0.0, 0, 200000)
    assert len(frame) == 900000


def test_send_topic_drops_frame_over_hard_cap(monkeypatch):
    loop = FakeLoop()
    monkeypatch.setattr(db, "LOOP", loop)
    c = db.Client(FakeHandler())
    c.send_topic("/huge", b"h" * (db.MAX_FRAME_BYTES + 1))
    loop.run()
    assert c.handler.written == []
    assert c.dropped_big == 1


class FakeFuture(object):
    def add_done_callback(self, cb):
        pass


class FakeHandler(object):
    def __init__(self):
        self.written = []

    def write_message(self, payload, binary=True):
        self.written.append(payload)
        return FakeFuture()


class FakeLoop(object):
    def __init__(self):
        self.calls = []

    def add_callback(self, cb, *args):
        self.calls.append((cb, args))

    def run(self):
        while self.calls:
            cb, args = self.calls.pop(0)
            cb(*args)
