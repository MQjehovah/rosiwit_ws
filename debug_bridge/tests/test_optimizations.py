import os
import struct
import sys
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


if __name__ == "__main__":
    unittest.main()
