# debug_bridge/tests/test_backpressure.py
#
# 2026-12-02 现场: 客户端慢读时 status 的时差从 2s 线性涨到 23s (读一帧睡 0.3s)。
# 桥的 send_topic 只做 IOLoop.add_callback, 没有背压 -> 链路消费不过来时无限堆积。
# 修复: 每话题只保留最新帧 + "在途字节"上限 (tornado write_message 的 Future 完成才减)。
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import debug_bridge as db  # noqa: E402


class FakeFuture(object):
    def __init__(self):
        self.callbacks = []
        self.done = False

    def add_done_callback(self, cb):
        if self.done:
            cb(self)
        else:
            self.callbacks.append(cb)

    def resolve(self):
        self.done = True
        for cb in self.callbacks:
            cb(self)
        self.callbacks = []


class FakeHandler(object):
    def __init__(self):
        self.written = []
        self.futures = []

    def write_message(self, payload, binary=True):
        # 模拟"链路慢": Future 挂起, 直到测试显式 resolve
        f = FakeFuture()
        self.written.append(payload)
        self.futures.append(f)
        return f


class FakeLoop(object):
    def __init__(self):
        self.calls = []

    def add_callback(self, cb, *args):
        self.calls.append((cb, args))

    def run(self):
        while self.calls:
            cb, args = self.calls.pop(0)
            cb(*args)


@pytest.fixture
def client(monkeypatch):
    loop = FakeLoop()
    monkeypatch.setattr(db, "LOOP", loop)
    c = db.Client(FakeHandler())
    return c


def test_backlog_is_bounded(client):
    # 200 帧 × 100KB 全部塞进去; 在途上限 256KB -> 最多写 3 帧, 其余丢弃
    for _ in range(200):
        client.send_topic("/global_map", b"x" * 100000)
        db.LOOP.run()
    limit = db.MAX_BUFFERED_BYTES
    assert limit > 0
    assert len(client.handler.written) <= limit // 100000 + 2
    assert client.unsent <= limit + 100000


def test_coalesce_per_topic_when_backlogged(client):
    # 用 A 把在途字节顶到上限之上 (每帧 100KB, 上限 256KB -> 写 3 帧后停)
    for _ in range(3):
        client.send_topic("/a", b"A" * 100000)
        db.LOOP.run()
    for i in range(50):
        client.send_topic("/a", ("A%02d" % i).encode() * 1000)
        client.send_topic("/b", ("B%02d" % i).encode() * 1000)
        db.LOOP.run()
    # 积压期间不应再写 (在途已超限)
    n_before = len(client.handler.written)
    assert n_before <= 4, n_before
    # 链路恢复: 只补发每话题的最新一帧
    for f in client.handler.futures:
        f.resolve()
    db.LOOP.run()
    tail = client.handler.written[n_before:]
    assert len(tail) == 2, tail
    a_last = [p for p in tail if p.startswith(b"A")]
    assert a_last and a_last[-1].startswith(b"A49"), "A 话题只应发最新帧"


def test_control_frames_not_dropped(client):
    # hello/error 这类控制帧不能因为链路积压被丢
    client.send_topic("/a", b"A" * 100000)
    db.LOOP.run()
    for _ in range(10):
        client.send_topic("/a", b"A" * 100000)
        db.LOOP.run()
    n = len(client.handler.written)
    client.send(b"HELLO")
    db.LOOP.run()
    assert len(client.handler.written) == n + 1
    assert client.handler.written[-1] == b"HELLO"
