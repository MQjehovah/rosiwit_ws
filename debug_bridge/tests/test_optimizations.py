import os
import struct
import sys
import threading
import types
import unittest

try:
    import tornado  # noqa: F401
except ImportError:
    tornado = types.ModuleType("tornado")
    for _name in ("web", "httpserver", "ioloop", "websocket"):
        _mod = types.ModuleType("tornado." + _name)
        if _name == "websocket":
            _mod.WebSocketHandler = object
        setattr(tornado, _name, _mod)
        sys.modules["tornado." + _name] = _mod
    sys.modules["tornado"] = tornado

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import debug_bridge as db  # noqa: E402


class OptimizationsTest(unittest.TestCase):
    def test_encode_maps_roundtrip_metadata(self):
        maps = [{
            "id": 13,
            "name": "scan_20261218_v7",
            "uuid": "1797625446465",
            "origin_x": -40.02,
            "origin_y": -14.07,
            "resolution": 0.05,
            "map_yaml": "/opt/xzrobot/maps/1797625446465/map.yaml",
            "current": True,
        }]
        frame = db.encode_maps(maps, "scan_20261218_v7")
        env = db.pb_decode(frame)
        body = db.pb_decode(env[db.ENV_MAPS])
        self.assertEqual(body[2], b"scan_20261218_v7")
        item = db.pb_decode(body[1])
        self.assertEqual(item[1], 13)
        self.assertEqual(item[2], b"scan_20261218_v7")
        self.assertEqual(item[3], b"1797625446465")
        self.assertAlmostEqual(item[4], -40.02, places=5)
        self.assertAlmostEqual(item[5], -14.07, places=5)
        self.assertAlmostEqual(item[6], 0.05, places=5)
        self.assertEqual(item[7], b"/opt/xzrobot/maps/1797625446465/map.yaml")
        self.assertEqual(item[8], 1)

    def test_encode_stat_has_perf_fields(self):
        frame = db.encode_stat("/scan", 10, 20, 100, 1000, 5.0, 3, 12.5, 4096, 7)
        env = db.pb_decode(frame)
        stat = db.pb_decode(env[db.ENV_STAT])
        self.assertEqual(stat[7], 3)
        self.assertAlmostEqual(stat[8], 12.5, places=3)
        self.assertEqual(stat[9], 4096)
        self.assertEqual(stat[10], 7)

    def test_encode_topic_cached_reuses_encoded_frame(self):
        calls = []
        orig = db.encode_within_budget

        def fake_encode(stream, data, voxel, max_points, max_bytes):
            calls.append((stream, voxel, max_points))
            return b"frame", voxel

        db.encode_within_budget = fake_encode
        try:
            db.ENCODE_CACHE.clear()
            data = {"recv": 123.0, "kind": "cloud"}
            a = db.encode_topic_cached("/scan", data, 0.1, 300000, 400000)
            b = db.encode_topic_cached("/scan", data, 0.1, 300000, 400000)
        finally:
            db.encode_within_budget = orig
            db.ENCODE_CACHE.clear()
        self.assertEqual(a, b)
        self.assertEqual(len(calls), 1)

    def test_cache_pin_toggle(self):
        db.set_cache_pin("/scan", True)
        self.assertTrue(db.is_cache_pinned("/scan"))
        db.set_cache_pin("/scan", False)
        self.assertFalse(db.is_cache_pinned("/scan"))

    def test_clear_all_caches_releases_memory(self):
        db.CACHE.set_tf(False, [{"parent": "map", "child": "base_link", "t": (0, 0, 0), "q": (0, 0, 0, 1)}])
        db.CACHE.slam = {"map_name": "demo"}
        db.CACHE.add_log(2, "/demo", "hello", 1.0)
        db.set_topic_data("/scan", {"kind": "laser", "stamp": 1.0})
        db.set_cloud("/global_map", [(0.0, 0.0, 0.0)], "map", 1.0)
        db.set_grid({"w": 2, "h": 2, "res": 0.1, "ox": 0, "oy": 0, "frame": "map", "stamp": 1.0, "data": [-1, -1, -1, -1]})
        db.set_cache_pin("/scan", True)
        with db.ENCODE_CACHE_LOCK:
            db.ENCODE_CACHE[("x", 1.0, 0.0, 0)] = (b"f", 0.0, 1.0)
        db.clear_all_caches()
        self.assertEqual(db.CACHE.tf_snapshot(False), [])
        self.assertIsNone(db.CACHE.slam)
        self.assertEqual(db.CACHE.max_log_seq(), 0)
        self.assertIsNone(db.get_topic_data("/scan"))
        self.assertIsNone(db.get_cloud("/global_map"))
        self.assertIsNone(db.get_grid())
        self.assertFalse(db.is_cache_pinned("/scan"))
        self.assertEqual(db.ENCODE_CACHE, {})

    def test_clear_all_caches_preserves_pinned_on_idle(self):
        db.set_topic_data("/pinned", {"kind": "cloud", "stamp": 1.0})
        db.set_topic_data("/temp", {"kind": "cloud", "stamp": 1.0})
        db.set_cache_pin("/pinned", True)
        db.set_cache_pin("/temp", False)
        db.CACHE.add_log(2, "/demo", "hello", 1.0)
        db.clear_all_caches(preserve_pinned=True)
        self.assertIsNotNone(db.get_topic_data("/pinned"))
        self.assertIsNone(db.get_topic_data("/temp"))
        self.assertTrue(db.is_cache_pinned("/pinned"))
        self.assertEqual(db.CACHE.max_log_seq(), 0)
        # 清理测试状态
        db.clear_all_caches(preserve_pinned=False)
        self.assertIsNone(db.get_topic_data("/pinned"))
        self.assertFalse(db.is_cache_pinned("/pinned"))

    def test_ros_release_all_unregisters_builtin_and_request_subs(self):
        class FakeSub(object):
            def __init__(self):
                self.unregistered = False

            def unregister(self):
                self.unregistered = True

        subs = [FakeSub() for _ in range(3)]
        pub = FakeSub()
        src = object.__new__(db.RosSource)
        src.lock = threading.Lock()
        src.subs = {"/tf": subs[0], "/slam/info": subs[1], "/global_map": subs[2]}
        src.sub_specs = {"/tf": ("cls", None, 0), "/slam/info": ("cls", None, 0), "/global_map": ("cls", None, 0)}
        src.topic_types = {"/tf": "tf2_msgs/TFMessage"}
        src.types_at = 1.0
        src.twist_pub = pub
        n = src.release_all()
        self.assertEqual(n, 3)
        self.assertEqual(src.subs, {})
        self.assertEqual(src.sub_specs, {})
        self.assertEqual(src.topic_types, {})
        self.assertIsNone(src.twist_pub)
        self.assertTrue(all(s.unregistered for s in subs))
        self.assertTrue(pub.unregistered)

    def test_on_close_marks_idle_when_last_client(self):
        class DummyClient(object):
            closed = False
            twist_active = False
            subs = {}

            def close_raw(self):
                pass

        class DummySource(object):
            def release_topic(self, topic):
                pass

        old_clients = list(db.CLIENTS)
        old_since = db.IDLE_SINCE
        old_source = db.SOURCE
        old_now = db.now
        try:
            client = DummyClient()
            handler = object.__new__(db.BridgeWS)
            handler.client = client
            db.CLIENTS[:] = [client]
            db.IDLE_SINCE = 0.0
            db.SOURCE = DummySource()
            db.now = lambda: 1234.0
            handler.on_close()
            self.assertEqual(db.CLIENTS, [])
            self.assertTrue(client.closed)
            self.assertEqual(db.IDLE_SINCE, 1234.0)
        finally:
            db.CLIENTS[:] = old_clients
            db.IDLE_SINCE = old_since
            db.SOURCE = old_source
            db.now = old_now

    def test_idle_release_only_after_timeout(self):
        old_release_s = db.IDLE_RELEASE_S
        old_since = db.IDLE_SINCE
        old_clients = list(db.CLIENTS)
        old_fn = db.release_all_resources
        calls = []
        try:
            db.IDLE_RELEASE_S = 10.0
            db.IDLE_SINCE = 100.0
            db.CLIENTS[:] = []
            db.release_all_resources = lambda duration=0.0: calls.append(duration)
            self.assertFalse(db.maybe_release_idle(109.0))
            self.assertEqual(calls, [])
            self.assertTrue(db.maybe_release_idle(111.0))
            self.assertEqual(len(calls), 1)
            self.assertEqual(db.IDLE_SINCE, 0.0)
            self.assertFalse(db.maybe_release_idle(200.0))
            self.assertEqual(len(calls), 1)

            # 有客户端时取消 idle 计时
            db.CLIENTS[:] = [object()]
            db.IDLE_SINCE = 100.0
            self.assertFalse(db.maybe_release_idle(999.0))
            self.assertEqual(db.IDLE_SINCE, 0.0)
            self.assertEqual(len(calls), 1)
        finally:
            db.IDLE_RELEASE_S = old_release_s
            db.IDLE_SINCE = old_since
            db.CLIENTS[:] = old_clients
            db.release_all_resources = old_fn


if __name__ == "__main__":
    unittest.main()
