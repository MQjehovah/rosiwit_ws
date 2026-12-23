#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Offline tests for scripts/reflector_absolute_node.py.

No ROS installation needed: rospy / sensor_msgs / geometry_msgs are stubbed
before the node module is loaded. Run from this directory:

    python3 -m unittest test_reflector_absolute_node
"""
import importlib.util
import math
import os
import struct
import sys
import tempfile
import types
import unittest

NODE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                         'scripts', 'reflector_absolute_node.py')
SCRIPTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts')
sys.path.insert(0, SCRIPTS)

# The two fixed high-intensity clusters seen every frame on 14004361's
# Vanjee 722: ~0.12 m from the lidar origin, 7 and 11 points.
LIDAR_ARTIFACTS = [(-0.11, 0.06, -0.02, 150.0)] * 7 + [(0.10, 0.06, -0.02, 150.0)] * 11
IDENTITY_MOUNT = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}


class _Stamp(object):
    def __init__(self, t=0.0):
        self.t = float(t)

    def to_sec(self):
        return self.t


class _Header(object):
    def __init__(self, t=0.0):
        self.stamp = _Stamp(t)
        self.frame_id = 'map'


class _Position(object):
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class _Orientation(object):
    def __init__(self, z=0.0, w=1.0):
        self.x = self.y = 0.0
        self.z, self.w = z, w


class _Pose(object):
    def __init__(self):
        self.position = _Position()
        self.orientation = _Orientation()


class _PoseStamped(object):
    def __init__(self, x=0.0, y=0.0, yaw=0.0, t=0.0):
        self.header = _Header(t)
        self.pose = _Pose()
        self.pose.position.x = x
        self.pose.position.y = y
        self.pose.orientation.z = math.sin(yaw / 2.0)
        self.pose.orientation.w = math.cos(yaw / 2.0)


class _PoseWithCovarianceStamped(object):
    def __init__(self):
        self.header = _Header()
        self.pose = types.SimpleNamespace(pose=_Pose(), covariance=[0.0] * 36)


class _String(object):
    def __init__(self, data=''):
        self.data = data


class _PointCloud2(object):
    def __init__(self, points, t=0.0):
        self.header = _Header(t)
        self._points = list(points)


class _Field(object):
    def __init__(self, name, offset):
        self.name, self.offset = name, offset


class _LaserScan(object):
    """Minimal LaserScan stub for 2D-laser reflector detection tests."""

    def __init__(self, ranges, intensities, angle_min=0.0, angle_increment=0.1,
                 range_min=0.1, range_max=30.0, t=0.0):
        self.header = _Header(t)
        self.ranges = list(ranges)
        self.intensities = list(intensities)
        self.angle_min = angle_min
        self.angle_increment = angle_increment
        self.range_min = range_min
        self.range_max = range_max


class _PointCloud2Raw(object):
    """带 fields/data 的点云: 只有它能走到 numpy 快路径。

    2026-12-09: 之前的测试桩都没有 fields, 所以 detect() 一直走 Python 回退,
    numpy 快路径 (实机在用的那条) 从没被测过, 同格不并查集的 bug 才漏了。
    """

    def __init__(self, points, t=0.0):
        self.header = _Header(t)
        self.fields = [_Field('x', 0), _Field('y', 4), _Field('z', 8),
                       _Field('intensity', 12)]
        self.point_step = 16
        self.width = len(points)
        self.height = 1
        self.data = b''.join(struct.pack('<ffff', *p) for p in points)


class _Publisher(object):
    def __init__(self, sink):
        self._sink = sink

    def publish(self, msg):
        self._sink.append(msg)


class _FakeRospy(types.ModuleType):
    def __init__(self):
        types.ModuleType.__init__(self, 'rospy')
        self.params = {}
        self.published = []
        self.logs = []
        self.subscribers = {}

    def get_param(self, name, default=None):
        return self.params if name == '~' else self.params.get(name, default)

    def Publisher(self, topic, type, queue_size):
        return _Publisher(self.published)

    def Subscriber(self, topic, type, cb=None, queue_size=None, **kwargs):
        if cb is not None:
            self.subscribers[topic] = cb
        return None

    def on_shutdown(self, cb):
        pass

    def init_node(self, *args, **kwargs):
        pass

    def spin(self):
        pass

    def _log(self, fmt, *args):
        self.logs.append(fmt % args if args else fmt)

    def loginfo(self, fmt, *args):
        self._log(fmt, *args)

    def logwarn(self, fmt, *args):
        self._log(fmt, *args)

    def logerr(self, fmt, *args):
        self._log(fmt, *args)

    def logwarn_throttle(self, period, fmt, *args):
        self._log(fmt, *args)

    def loginfo_throttle(self, period, fmt, *args):
        self._log(fmt, *args)


def load_node_with_stubs():
    """Import the node module against fake ROS modules.

    Returns (node_module, fake_rospy). The fake rospy holds the private
    parameter dict (``params``) and everything published on /absolute_pose
    (``published``).
    """
    fake_rospy = _FakeRospy()
    sensor_msgs = types.ModuleType('sensor_msgs')
    sensor_msgs.msg = types.ModuleType('sensor_msgs.msg')
    sensor_msgs.msg.PointCloud2 = _PointCloud2
    sensor_msgs.msg.LaserScan = _LaserScan
    sensor_msgs.point_cloud2 = types.ModuleType('sensor_msgs.point_cloud2')
    sensor_msgs.point_cloud2.read_points = (
        lambda msg, field_names=None, skip_nans=False: iter(msg._points))
    geometry_msgs = types.ModuleType('geometry_msgs')
    geometry_msgs.msg = types.ModuleType('geometry_msgs.msg')
    geometry_msgs.msg.PoseWithCovarianceStamped = _PoseWithCovarianceStamped
    geometry_msgs.msg.PoseStamped = _PoseStamped
    std_msgs = types.ModuleType('std_msgs')
    std_msgs.msg = types.ModuleType('std_msgs.msg')
    std_msgs.msg.String = _String
    stubs = {'rospy': fake_rospy,
             'sensor_msgs': sensor_msgs,
             'sensor_msgs.msg': sensor_msgs.msg,
             'sensor_msgs.point_cloud2': sensor_msgs.point_cloud2,
             'geometry_msgs': geometry_msgs,
             'geometry_msgs.msg': geometry_msgs.msg,
             'std_msgs': std_msgs,
             'std_msgs.msg': std_msgs.msg}
    saved = dict((k, sys.modules.get(k)) for k in stubs)
    sys.modules.update(stubs)
    try:
        spec = importlib.util.spec_from_file_location('reflector_absolute_node', NODE_PATH)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        for key, value in saved.items():
            if value is None:
                sys.modules.pop(key, None)
            else:
                sys.modules[key] = value
    return module, fake_rospy


def reflectors(*xy):
    return [{'x': x, 'y': y} for x, y in xy]


class ReflectorNodeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module, cls.rospy = load_node_with_stubs()

    def setUp(self):
        self.rospy.params = {}
        self.rospy.published = []
        self.rospy.logs = []
        self.node = self.module.ReflectorNode()

    def make_node(self, **params):
        self.rospy.params = dict(params)
        self.rospy.published = []
        self.node = self.module.ReflectorNode()
        return self.node

    def cloud(self, points, t=100.0):
        return self.module.PointCloud2(points, t)

    def pose_msg(self, x=0.0, y=0.0, yaw=0.0, t=100.0):
        return self.module.PoseStamped(x, y, yaw, t)

    # ---- 多地图/多楼层: 反光贴按当前地图目录隔离 ----
    def test_map_dir_loads_only_that_maps_reflectors(self):
        d = tempfile.mkdtemp()
        with open(os.path.join(d, 'reflectors.yaml'), 'w') as f:
            f.write('reflectors:\n  - {x: 10.0, y: 20.0}\n')
        node = self.make_node(reflectors=reflectors((1.0, 2.0)))
        # 收到当前地图目录前, 仍可使用启动参数里的全局反光贴 (兼容旧配置).
        self.assertEqual([(1.0, 2.0)], node.known)
        node.map_dir_cb(self.module.String(d))
        self.assertEqual([(10.0, 20.0)], node.known)
        # 换图过程中 SLAM 先发空路径: 旧图反光贴必须立即失效.
        node.map_dir_cb(self.module.String(''))
        self.assertEqual([], node.known)

    def test_map_dir_accepts_map_file_path_and_missing_config(self):
        d = tempfile.mkdtemp()
        node = self.make_node(reflectors=reflectors((1.0, 2.0)))
        node.map_dir_cb(self.module.String(os.path.join(d, 'map.yaml')))
        self.assertEqual([], node.known)     # 该地图没有反光贴文件 -> 禁止跨图沿用
        self.assertEqual(d, node.map_dir)

    def test_calibrate_writes_into_current_map_dir(self):
        d = tempfile.mkdtemp()
        node = self.make_node(mode='calibrate', current_map_dir=d)
        node.save_calib()
        self.assertTrue(os.path.isfile(os.path.join(d, 'reflectors.yaml')))

    def test_no_absolute_fix_during_map_switch(self):
        node = self.make_node(reflectors=reflectors((1.0, 2.0)))
        node.map_dir_cb(self.module.String(''))
        node.pose_cb(self.module.PoseStamped(0.0, 0.0, 0.0, t=1.0))
        node.handle_detections([(1.0, 2.0), (3.0, 4.0)], _Stamp(1.0))
        self.assertEqual([], self.rospy.published)

    # ---- detect ----
    def test_detect_ignores_returns_closer_than_min_range(self):
        # Break: dropping the range filter -> the two ~0.12 m lidar artifacts
        # come back as reflector candidates in every frame.
        node = self.make_node(min_range=0.3)
        dets = node.detect(self.cloud(LIDAR_ARTIFACTS + [(3.0, 0.5, -0.1, 200.0)] * 5))
        self.assertEqual(1, len(dets))
        self.assertAlmostEqual(3.0, dets[0][0], places=5)
        self.assertAlmostEqual(0.5, dets[0][1], places=5)

    # ---- detect: numpy 快路径 (2026-12-09) ----
    def test_numpy_fast_path_keeps_cluster_inside_one_cell(self):
        # Break: 只在相邻格并查集 -> 整簇落在一个 0.2m 格子里时退化成 5 个单点,
        # 被 min_pts 全滤掉, 这一帧什么都检测不到。
        node = self.make_node(min_range=0.3, cluster_link_dist=0.2)
        dets = node.detect(_PointCloud2Raw([(3.0, 0.5, -0.1, 200.0)] * 5))
        self.assertEqual(1, len(dets))
        self.assertAlmostEqual(3.0, dets[0][0], places=5)
        self.assertAlmostEqual(0.5, dets[0][1], places=5)

    def test_numpy_fast_path_does_not_merge_across_cell_diagonal(self):
        # 同一个格子里最远可达 link*sqrt(3), 所以"同格"不等于"同簇"。
        # 两点相距 0.19*sqrt(3)=0.33m > 0.2m, 必须分成两簇。
        node = self.make_node(min_range=0.3, cluster_link_dist=0.2)
        pts = ([(3.0, 0.0, 0.0, 200.0)] * 5
               + [(3.19, 0.19, 0.19, 200.0)] * 5)
        self.assertEqual(2, len(node.detect(_PointCloud2Raw(pts))))

    def test_numpy_fast_path_agrees_with_python_fallback(self):
        # 两条路径必须给同一组质心, 否则实机和离线回放会对不上。
        pts = ([(3.0, 0.0, 0.0, 200.0)] * 5
               + [(3.0, 0.6, 0.0, 200.0)] * 5
               + [(5.0, 0.0, 0.0, 200.0)] * 3
               + [(6.0, 0.0, 0.0, 50.0)] * 5)      # 低强度, 两条路径都要滤掉
        node = self.make_node(min_range=0.3, cluster_link_dist=0.2)
        msg = _PointCloud2Raw(pts)
        msg._points = list(pts)
        fast = sorted(tuple(round(v, 6) for v in c) for c in node.detect(msg))
        slow = sorted(tuple(round(v, 6) for v in c) for c in node._detect_py(msg))
        self.assertEqual(slow, fast)
        self.assertEqual(3, len(fast))


    # ---- 2D laser source (/scan intensity) ----
    def scan(self, ranges, intensities, angle_min=0.0, angle_increment=0.1,
             range_min=0.1, range_max=30.0, t=100.0):
        return self.module.LaserScan(ranges, intensities, angle_min,
                                     angle_increment, range_min, range_max, t)

    def test_scan_detect_clusters_high_intensity_beams(self):
        # 2026-12-21 140045E5: 2D laser /scan intensities saturate at 1000 on
        # reflective stickers, normal surfaces <= ~100. Contiguous high beams
        # form one cluster; low-intensity and too-close returns are ignored.
        node = self.make_node(source='scan', min_range=0.3,
                              scan_intensity_min=200.0,
                              scan_cluster_min_pts=1)
        ranges = [3.0] * 10 + [0.1, 3.0]
        ints = [50.0] * 8 + [1000.0, 1000.0, 1000.0, 1000.0]
        inc = 0.1
        dets = node.detect_scan(self.scan(ranges, ints, angle_min=0.0,
                                          angle_increment=inc))
        # indices 8,9 form one cluster; 10 is inside min_range -> ignored;
        # 11 is a separate 1-beam cluster.
        self.assertEqual(2, len(dets))
        dets = sorted(dets)
        self.assertAlmostEqual(3.0 * math.cos(1.1), dets[0][0], places=5)
        self.assertAlmostEqual(3.0 * math.sin(1.1), dets[0][1], places=5)
        self.assertAlmostEqual(1.5 * (math.cos(0.8) + math.cos(0.9)),
                               dets[1][0], places=5)
        self.assertAlmostEqual(1.5 * (math.sin(0.8) + math.sin(0.9)),
                               dets[1][1], places=5)

    def test_scan_cb_publishes_pose_from_known_reflectors_with_extrinsic(self):
        node = self.make_node(source='scan', min_range=0.3,
                              scan_intensity_min=200.0,
                              scan_cluster_min_pts=1,
                              scan_in_base={'x': 0.47, 'y': 0.0, 'yaw': 0.0},
                              max_match_range=20.0,
                              reflectors=reflectors((10.47, 0.0), (11.47, 2.0)))
        node.pose_cb(self.pose_msg(0.0, 0.0, 0.0, 100.0))
        a0 = 0.0
        a1 = math.atan2(2.0, 11.0)
        r0 = 10.0
        r1 = math.hypot(11.0, 2.0)
        ranges = [r0, 3.0, r1]
        ints = [1000.0, 50.0, 1000.0]
        node.scan_cb(self.scan(ranges, ints, angle_min=0.0,
                               angle_increment=a1 / 2.0, t=100.0))
        self.assertEqual(1, len(self.rospy.published))
        msg = self.rospy.published[0]
        self.assertAlmostEqual(0.0, msg.pose.pose.position.x, places=3)
        self.assertAlmostEqual(0.0, msg.pose.pose.position.y, places=3)

    def test_scan_cb_keeps_old_cloud_default(self):
        node = self.make_node(min_range=0.3, cluster_link_dist=0.2)
        self.assertEqual('cloud', node.source)
        self.assertEqual(1, len(node.detect(self.cloud(
            [(3.0, 0.5, -0.1, 200.0)] * 5))))

    # ---- match: association gates ----
    def test_match_ignores_known_reflectors_beyond_max_match_range(self):
        # Break: matching against every known reflector -> a far pair with the
        # same geometry wins (50 m false fix) because it is enumerated first.
        node = self.make_node(max_match_range=15.0)
        node.known = [(60.0, 0.0), (60.0, 2.0), (10.0, 0.0), (10.0, 2.0)]
        node.pose = (0.0, 0.0, 0.0, 100.0)
        m = node.match([(10.0, 0.0), (10.0, 2.0)])
        self.assertIsNotNone(m)
        self.assertLess(math.hypot(m[0], m[1]), 0.05)

    def test_match_rejects_fit_with_position_correction_over_limit(self):
        # Break: no correction gate -> a 2-point fit shifted by one reflector
        # spacing (3 m) is accepted because every 2-point fit has zero residual.
        node = self.make_node(max_correction=2.0)
        node.known = [(5.0, 0.0), (5.0, 3.0), (5.0, 6.0)]
        node.pose = (0.0, 0.0, 0.0, 100.0)
        m = node.match([(5.0, 3.0), (5.0, 6.0)])
        self.assertIsNotNone(m)
        self.assertLess(math.hypot(m[0], m[1]), 0.05)

    def test_match_prefers_three_reflector_agreement_over_exact_two_point_alias(self):
        # Four reflectors in a rectangle. Three are seen (B, C, D). Two-point
        # fits are always exact, and (A,B)->(C,D) is an exact alias 3 m away
        # that no residual or range gate can reject; it is enumerated first.
        # Break: smallest-residual selection -> the 3 m alias wins.
        node = self.make_node(max_correction=5.0)
        node.known = [(0.0, 0.0), (4.0, 0.0), (0.0, 3.0), (4.0, 3.0)]
        node.pose = (0.0, 0.0, 0.0, 100.0)
        m = node.match([(4.0, 0.0), (0.0, 3.0), (4.0, 3.0)])
        self.assertIsNotNone(m)
        self.assertLess(math.hypot(m[0], m[1]), 0.1)

    # ---- match: covariance orientation ----
    def test_match_bearing_is_line_of_sight_from_estimated_pose(self):
        # Robot at (50,0), reflectors at (50,5),(52,5): the line of sight from
        # the estimated pose to the reflector mean (51,5) is atan2(5,1) = 78.7deg.
        # Break: bearing taken from the correction vector (rx,ry) ~ (0,0) -> it
        # becomes the map-origin-to-reflector direction, atan2(5,51) = 5.6deg.
        node = self.make_node()
        node.known = [(50.0, 5.0), (52.0, 5.0)]
        node.pose = (50.0, 0.0, 0.0, 100.0)
        m = node.match([(50.0, 5.0), (52.0, 5.0)])
        self.assertIsNotNone(m)
        self.assertAlmostEqual(math.degrees(math.atan2(5.0, 1.0)),
                               math.degrees(m[4]), places=1)

    # ---- cloud_cb end to end ----
    def test_cloud_cb_publishes_pose_from_nearby_reflectors_only(self):
        # Break: any of the three gates missing -> the published pose is the
        # 50 m false fix, or nothing is published.
        node = self.make_node(min_range=0.3, max_match_range=15.0,
                              lidar_in_base=IDENTITY_MOUNT,
                              reflectors=reflectors((60.0, 0.0), (60.0, 2.0),
                                                    (10.0, 0.0), (10.0, 2.0)))
        node.pose_cb(self.pose_msg(0.0, 0.0, 0.0, 100.0))
        pts = (LIDAR_ARTIFACTS + [(10.0, 0.0, -0.1, 200.0)] * 5
               + [(10.0, 2.0, -0.1, 200.0)] * 5)
        node.cloud_cb(self.cloud(pts, 100.0))
        self.assertEqual(1, len(self.rospy.published))
        msg = self.rospy.published[0]
        self.assertAlmostEqual(0.0, msg.pose.pose.position.x, places=5)
        self.assertAlmostEqual(0.0, msg.pose.pose.position.y, places=5)

    def test_cloud_cb_publishes_nothing_when_only_far_reflectors_are_known(self):
        # Break: no range gate -> the far pair is matched, 50 m away.
        node = self.make_node(min_range=0.3, max_match_range=15.0,
                              lidar_in_base=IDENTITY_MOUNT,
                              reflectors=reflectors((60.0, 0.0), (60.0, 2.0)))
        node.pose_cb(self.pose_msg(0.0, 0.0, 0.0, 100.0))
        pts = [(10.0, 0.0, -0.1, 200.0)] * 5 + [(10.0, 2.0, -0.1, 200.0)] * 5
        node.cloud_cb(self.cloud(pts, 100.0))
        self.assertEqual([], self.rospy.published)

    def test_published_covariance_is_weak_along_line_of_sight(self):
        # Reflectors mostly to the LEFT of the robot (bearing 78.7deg): the
        # range (weak) axis is ~y, the lateral (strong) axis ~x.
        # Hand-derived: cov[7]/cov[0] = 0.0217/0.0033 = 6.6 (> 4).
        # Break: wrong bearing (5.6deg) swaps the axes -> ratio 0.15.
        node = self.make_node(lidar_in_base=IDENTITY_MOUNT,
                              reflectors=reflectors((50.0, 5.0), (52.0, 5.0)))
        node.pose_cb(self.pose_msg(50.0, 0.0, 0.0, 100.0))
        pts = [(0.0, 5.0, -0.1, 200.0)] * 5 + [(2.0, 5.0, -0.1, 200.0)] * 5
        node.cloud_cb(self.cloud(pts, 100.0))
        self.assertEqual(1, len(self.rospy.published))
        cov = self.rospy.published[0].pose.covariance
        self.assertGreater(cov[7], 4.0 * cov[0])

    # ---- calibrate ----
    def test_calibrate_ignores_near_lidar_artifacts(self):
        # Break: range filter applied only on the locate path -> calibrate
        # records the two artifacts as reflectors next to the real one.
        node = self.make_node(mode='calibrate', min_range=0.3,
                              lidar_in_base=IDENTITY_MOUNT)
        for i in range(30):
            t = 100.0 + 0.5 * i
            node.pose_cb(self.pose_msg(0.0, 0.0, 0.0, t))
            node.cloud_cb(self.cloud(LIDAR_ARTIFACTS + [(10.0, 0.0, -0.1, 200.0)] * 5, t))
        stable = node.stable()
        self.assertEqual(1, len(stable))
        self.assertAlmostEqual(10.0, stable[0][0], places=3)
        self.assertAlmostEqual(0.0, stable[0][1], places=3)


if __name__ == '__main__':
    unittest.main()
