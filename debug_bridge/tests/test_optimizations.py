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

    def test_encode_within_budget_shrinks_cloud_until_it_fits(self):
        calls = []

        def fake_encode(stream, data, sub):
            calls.append((sub.get("voxel"), sub.get("max")))
            # 模拟压缩后大小与点数上限成正比
            return b"x" * int((sub.get("max") or 0) * 20)

        orig = db.encode_topic_frame
        db.encode_topic_frame = fake_encode
        try:
            frame, used_voxel = db.encode_within_budget(
                "/slam/debug/overlay_map", {"kind": "cloud"}, 0.3, 1000000, 393216
            )
        finally:
            db.encode_topic_frame = orig
        self.assertLessEqual(len(frame), 393216)
        self.assertGreater(used_voxel, 0.3)
        self.assertLess(calls[-1][1], 1000000)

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
            subs_lock = threading.RLock()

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

    def test_encode_cloud_crops_by_robot_radius_and_reports_meta(self):
        data = {
            "kind": db.KIND_CLOUD,
            "frame": "map",
            "stamp": 1.0,
            "has_intensity": False,
            "points": [
                (1.0, 0.0, 0.0),
                (0.0, -4.9, 0.0),
                (10.0, 0.0, 0.0),
                (20.0, 0.0, 0.0),
                (21.0, 0.0, 0.0),
            ],
        }
        frame = db.encode_cloud(
            "/slam/debug/overlay_map", data, 0.0, db.MAX_CLOUD_POINTS, 5.0, (0.0, 0.0)
        )
        env = db.pb_decode(frame)
        cloud = db.pb_decode(env[3])
        self.assertEqual(cloud.get(2), 2, "only points inside 5m stay")
        self.assertEqual(cloud.get(14), db.MAX_CLOUD_POINTS)
        self.assertEqual(cloud.get(15), 5, "source_count keeps pre-crop count")
        self.assertAlmostEqual(cloud.get(16), 5.0, places=5)
        self.assertAlmostEqual(cloud.get(17, 0.0), 0.0, places=5)
        self.assertAlmostEqual(cloud.get(18, 0.0), 0.0, places=5)

    def test_prepare_cloud_range_uses_robot_pose_and_falls_back(self):
        old_slam = db.CACHE.slam
        old_tf_static = dict(db.CACHE.tf_static)
        old_tf_dynamic = dict(db.CACHE.tf_dynamic)
        try:
            db.CACHE.tf_static.clear()
            db.CACHE.tf_dynamic.clear()
            db.CACHE.slam = {"x": 12.5, "y": -3.0}
            rr, center, warn = db.prepare_cloud_range(
                {"kind": db.KIND_CLOUD, "frame": "map"}, 30.0
            )
            self.assertEqual(rr, 30.0)
            self.assertEqual(center, (12.5, -3.0))
            self.assertEqual(warn, "")

            db.CACHE.slam = None
            rr, center, warn = db.prepare_cloud_range(
                {"kind": db.KIND_CLOUD, "frame": "map"}, 30.0
            )
            self.assertEqual(rr, 0.0)
            self.assertIsNone(center)
            self.assertIn("robot pose unavailable", warn)

            db.CACHE.slam = {"x": 12.5, "y": -3.0}
            rr, center, warn = db.prepare_cloud_range(
                {"kind": db.KIND_CLOUD, "frame": "lidar"}, 30.0
            )
            self.assertEqual(rr, 0.0)
            self.assertIn("not map", warn)
        finally:
            db.CACHE.slam = old_slam
            db.CACHE.tf_static.clear()
            db.CACHE.tf_static.update(old_tf_static)
            db.CACHE.tf_dynamic.clear()
            db.CACHE.tf_dynamic.update(old_tf_dynamic)

    def test_encode_within_budget_passes_range_and_center(self):
        seen = []

        def fake_encode(stream, data, sub):
            seen.append(dict(sub))
            return b"ok"

        orig = db.encode_topic_frame
        db.encode_topic_frame = fake_encode
        try:
            frame, _ = db.encode_within_budget(
                "/slam/debug/overlay_map", {"kind": db.KIND_CLOUD}, 0.1, 100, 1000,
                range_radius=25.0, center=(1.5, 2.5),
            )
        finally:
            db.encode_topic_frame = orig
        self.assertEqual(frame, b"ok")
        self.assertEqual(seen[0]["range"], 25.0)
        self.assertEqual(seen[0]["center"], (1.5, 2.5))

    def test_publisher_loop_survives_unexpected_exception(self):
        calls = []
        logs = []
        orig_maybe = db.maybe_release_idle
        orig_log = db.log
        orig_stop = db.STOP

        def fake_maybe(t0):
            calls.append(t0)
            if len(calls) == 1:
                raise RuntimeError("boom")
            db.STOP.set()
            return False

        db.maybe_release_idle = fake_maybe
        db.log = lambda msg: logs.append(msg)
        db.STOP = threading.Event()
        try:
            db.publisher_loop()
        finally:
            db.maybe_release_idle = orig_maybe
            db.log = orig_log
            db.STOP = orig_stop
        self.assertGreaterEqual(len(calls), 2)
        self.assertTrue(any("publisher loop error" in m for m in logs))


if __name__ == "__main__":
    unittest.main()
