import os
import struct
import sys
import types
import unittest

try:
    import tornado  # noqa: F401
except ImportError:
    # 纯编码测试不需要 Web 服务；在未安装 tornado 的机器上提供最小 import stub。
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


class _Header(object):
    frame_id = "laser"
    stamp = 1.25

    class _Stamp(object):
        @staticmethod
        def to_sec():
            return 1.25

    stamp = _Stamp()


class _LaserScan(object):
    def __init__(self, ranges, intensities):
        self.header = _Header()
        self.angle_min = 0.0
        self.angle_max = 3.14
        self.angle_increment = 0.01
        self.range_min = 0.1
        self.range_max = 20.0
        self.ranges = ranges
        self.intensities = intensities


class LaserIntensityTest(unittest.TestCase):
    def test_laser_dict_preserves_intensities(self):
        data = db.laser_dict(_LaserScan([1.0, 2.0], [10.0, 20.0]))
        self.assertEqual(data["intensities"], [10.0, 20.0])

    def test_encode_laser_roundtrips_intensities(self):
        frame = db.encode_laser(
            {
                "frame": "laser",
                "stamp": 1.25,
                "angle_min": 0.0,
                "angle_max": 3.14,
                "angle_increment": 0.01,
                "range_min": 0.1,
                "range_max": 20.0,
                "ranges": [1.0, 2.0, 3.0],
                "intensities": [10.0, 20.5, 800.0],
            },
            "/scan",
        )
        env = db.pb_decode(frame)
        laser = db.pb_decode(env[db.ENV_LASER])
        raw_i = laser.get(9, b"")
        self.assertEqual(len(raw_i), 3 * 4)
        self.assertEqual(struct.unpack("<3f", raw_i), (10.0, 20.5, 800.0))

    def test_encode_laser_without_intensities_omits_field(self):
        frame = db.encode_laser(
            {
                "frame": "laser",
                "stamp": 1.25,
                "angle_min": 0.0,
                "angle_max": 3.14,
                "angle_increment": 0.01,
                "range_min": 0.1,
                "range_max": 20.0,
                "ranges": [1.0, 2.0],
                "intensities": [],
            },
            "/scan",
        )
        env = db.pb_decode(frame)
        laser = db.pb_decode(env[db.ENV_LASER])
        self.assertNotIn(9, laser)

    def test_laser_dict_without_intensities_returns_empty_list(self):
        data = db.laser_dict(_LaserScan([1.0, 2.0], []))
        self.assertEqual(data["intensities"], [])


if __name__ == "__main__":
    unittest.main()
