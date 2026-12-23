#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""reflector_observe_node.py 的离线测试 (桩掉 ROS, 不需要 rosrun)。

    python3 -m unittest test_reflector_observe_node
"""
import importlib.util
import json
import math
import os
import struct
import sys
import tempfile
import types
import unittest

import yaml

NODE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                         'scripts', 'reflector_observe_node.py')
SCRIPTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts')
sys.path.insert(0, SCRIPTS)
from reflector_pairs import canonical_axis, read_jsonl

IDENTITY_MOUNT = {'x': 0.0, 'y': 0.0, 'z': 0.0,
                  'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}


class _Stamp(object):
    def __init__(self, t=0.0):
        self.t = float(t)

    def to_sec(self):
        return self.t


class _Header(object):
    def __init__(self, t=0.0):
        self.stamp = _Stamp(t)
        self.frame_id = 'map'


class _Field(object):
    def __init__(self, name, offset):
        self.name, self.offset = name, offset


class _PointCloud2(object):
    def __init__(self, points, t=0.0):
        self.header = _Header(t)
        self.fields = [_Field('x', 0), _Field('y', 4), _Field('z', 8),
                       _Field('intensity', 12)]
        self.point_step = 16
        self.width = len(points)
        self.height = 1
        self.data = b''.join(struct.pack('<ffff', *p) for p in points)


class _LaserScan(object):
    def __init__(self, ranges, intensities, t=0.0,
                 angle_min=-2.18, angle_max=2.18,
                 angle_increment=0.00436325,
                 range_min=0.1, range_max=30.0):
        self.header = _Header(t)
        self.header.frame_id = 'laser'
        self.angle_min = angle_min
        self.angle_max = angle_max
        self.angle_increment = angle_increment
        self.range_min = range_min
        self.range_max = range_max
        self.ranges = list(ranges)
        self.intensities = list(intensities)


class _Pose(object):
    def __init__(self):
        self.position = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.orientation = types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)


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


class _Publisher(object):
    def __init__(self, topic, sink):
        self.topic, self._sink = topic, sink

    def publish(self, msg):
        self._sink.append((self.topic, msg))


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
        return _Publisher(topic, self.published)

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
    fake = _FakeRospy()
    sensor_msgs = types.ModuleType('sensor_msgs')
    sensor_msgs.msg = types.ModuleType('sensor_msgs.msg')
    sensor_msgs.msg.PointCloud2 = _PointCloud2
    sensor_msgs.msg.LaserScan = _LaserScan
    geometry_msgs = types.ModuleType('geometry_msgs')
    geometry_msgs.msg = types.ModuleType('geometry_msgs.msg')
    geometry_msgs.msg.PoseStamped = _PoseStamped
    geometry_msgs.msg.PoseWithCovarianceStamped = _PoseWithCovarianceStamped
    std_msgs = types.ModuleType('std_msgs')
    std_msgs.msg = types.ModuleType('std_msgs.msg')
    std_msgs.msg.String = _String
    stubs = {'rospy': fake,
             'sensor_msgs': sensor_msgs,
             'sensor_msgs.msg': sensor_msgs.msg,
             'geometry_msgs': geometry_msgs,
             'geometry_msgs.msg': geometry_msgs.msg,
             'std_msgs': std_msgs,
             'std_msgs.msg': std_msgs.msg}
    saved = dict((k, sys.modules.get(k)) for k in stubs)
    sys.modules.update(stubs)
    try:
        spec = importlib.util.spec_from_file_location('reflector_observe_node',
                                                      NODE_PATH)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        for key, value in saved.items():
            if value is None:
                sys.modules.pop(key, None)
            else:
                sys.modules[key] = value
    return module, fake


class ObserveNodeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module, cls.rospy = load_node_with_stubs()

    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.rospy.params = {}
        self.rospy.published = []
        self.rospy.logs = []

    def make_node(self, **params):
        base = dict(lidar_in_base=IDENTITY_MOUNT, intensity_min=150.0,
                    min_range=0.3, cluster_link_dist=0.08,
                    observation_min_interval=0.0)
        base.update(params)
        self.rospy.params = base
        node = self.module.ReflectorObserveNode()
        self.addCleanup(node.shutdown)
        return node

    def cloud(self, points, t=10.0):
        return self.module.PointCloud2(points, t)

    # ---- 多地图/多楼层: 反光贴按当前地图目录隔离 ----
    def test_map_dir_loads_pair_landmarks_and_session(self):
        d = os.path.join(self.tmp, 'floor3')
        os.makedirs(d)
        with open(os.path.join(d, 'reflectors.yaml'), 'w') as f:
            yaml.safe_dump({'map_id': 'floor3',
                            'pair_landmarks': [{'name': 'A-1', 'x': 10.0, 'y': 20.0}],
                            'board_landmarks': [{'name': 'L1', 'x': 1.0, 'y': 2.0}]}, f)
        node = self.make_node(
            reflector_pairs=[{'code': 0.20, 'name': 'A-1'}],
            pair_landmarks=[{'name': 'A-1', 'x': 99.0, 'y': 99.0}],
            publish_absolute=True)
        self.assertEqual(99.0, node.landmarks['A-1'][0])
        node.map_dir_cb(self.module.String(d))
        self.assertEqual((10.0, 20.0), node.landmarks['A-1'])
        self.assertEqual('floor3', node.session)
        self.assertIsNotNone(node.board_matcher)
        # 换图开始: 空路径立即清空上一层的反光贴.
        node.map_dir_cb(self.module.String(''))
        self.assertEqual({}, node.landmarks)
        self.assertEqual('', node.session)
        self.assertIsNone(node.board_matcher)

    def test_map_dir_without_config_does_not_reuse_global_landmarks(self):
        d = os.path.join(self.tmp, 'floor_without_reflectors')
        os.makedirs(d)
        node = self.make_node(
            pair_landmarks=[{'name': 'A-1', 'x': 99.0, 'y': 99.0}])
        node.map_dir_cb(self.module.String(os.path.join(d, 'map.yaml')))
        self.assertEqual({}, node.landmarks)
        self.assertEqual('floor_without_reflectors', node.session)

    def test_no_observations_during_map_switch(self):
        log = os.path.join(self.tmp, 'obs_switch.jsonl')
        node = self.make_node(
            observation_log=log,
            reflector_pairs=[{'code': 0.20, 'name': 'A-1'}])
        node.map_dir_cb(self.module.String(''))
        node.cloud_cb(self.cloud([(3.0, 0.0, 0.0, 200.0)] * 5 +
                                 [(3.0, 0.20, 0.0, 200.0)] * 5, 10.0))
        self.assertEqual([], read_jsonl(log))

    def test_records_pair_in_body_frame_and_publishes_no_pose_by_default(self):
        log = os.path.join(self.tmp, 'obs.jsonl')
        node = self.make_node(
            observation_log=log,
            reflector_pairs=[{'code': 0.20, 'name': 'A-1'}],
            publish_absolute=False)
        pts = [(3.0, 0.0, 0.0, 200.0)] * 5 + [(3.0, 0.20, 0.0, 200.0)] * 5
        node.cloud_cb(self.cloud(pts, 10.0))

        rows = read_jsonl(log)
        self.assertEqual(1, len(rows))
        obs = rows[0]
        self.assertEqual('reflector_pair', obs['type'])
        self.assertEqual('A-1', obs['key'])
        self.assertAlmostEqual(3.0, obs['x'], places=3)
        self.assertAlmostEqual(0.10, obs['y'], places=3)
        self.assertNotIn('map_x', obs)

        topics = [t for (t, _) in self.rospy.published]
        self.assertIn('/reflector_observations', topics)
        self.assertNotIn('/absolute_pose_reflector_pair', topics)
        # 观测话题上就是账本里那一行
        payload = [m for (t, m) in self.rospy.published if t == '/reflector_observations'][0]
        self.assertEqual('A-1', json.loads(payload.data)['key'])

    def test_scan_2d_records_pair_with_source(self):
        log = os.path.join(self.tmp, 'obs2d.jsonl')
        node = self.make_node(
            use_2d=True, scan_intensity_min=500.0,
            laser_in_base=IDENTITY_MOUNT,
            observation_log=log,
            reflector_pairs=[{'code': 0.20, 'name': 'A-1'}])
        n = 1000
        amin = -2.18
        inc = 0.00436325
        ranges = [20.0] * n
        intens = [50.0] * n
        # 两块反光贴: (3.0, -0.1) 和 (3.0, +0.1), 间距 0.20m
        for y in (-0.1, 0.1):
            ang = math.atan2(y, 3.0)
            c = int(round((ang - amin) / inc))
            for i in range(c - 3, c + 4):
                if 0 <= i < n:
                    ranges[i] = math.hypot(3.0, y)
                    intens[i] = 1000.0
        scan = self.module.LaserScan(ranges, intens, t=10.0,
                                     angle_min=amin, angle_max=2.18,
                                     angle_increment=inc)
        node.scan_cb(scan)
        rows = read_jsonl(log)
        self.assertEqual(1, len(rows))
        self.assertEqual('A-1', rows[0]['key'])
        self.assertEqual('2d', rows[0]['source'])
        self.assertAlmostEqual(3.0, rows[0]['x'], delta=0.03)
        self.assertAlmostEqual(0.0, rows[0]['y'], delta=0.03)

    def _make_scan_pair(self):
        n = 1000
        amin = -2.18
        inc = 0.00436325
        ranges = [20.0] * n
        intens = [50.0] * n
        for y in (-0.1, 0.1):
            ang = math.atan2(y, 3.0)
            c = int(round((ang - amin) / inc))
            for i in range(c - 3, c + 4):
                if 0 <= i < n:
                    ranges[i] = math.hypot(3.0, y)
                    intens[i] = 1000.0
        return self.module.LaserScan(ranges, intens, t=10.0,
                                     angle_min=amin, angle_max=2.18,
                                     angle_increment=inc)

    def test_scan_2d_landmark_gate_rejects_false_pair_far_from_landmark(self):
        log = os.path.join(self.tmp, 'obs2d_gate.jsonl')
        node = self.make_node(
            use_2d=True, scan_intensity_min=500.0,
            laser_in_base=IDENTITY_MOUNT,
            observation_log=log,
            reflector_pairs=[{'code': 0.20, 'name': 'A-1'}],
            pair_landmarks=[{'name': 'A-1', 'x': 50.0, 'y': 50.0}],
            scan_landmark_gate=2.0)
        node.pose_cb(self.module.PoseStamped(0.0, 0.0, 0.0, t=10.0))
        node.scan_cb(self._make_scan_pair())
        self.assertEqual([], read_jsonl(log))

    def test_scan_2d_landmark_gate_accepts_pair_near_landmark(self):
        log = os.path.join(self.tmp, 'obs2d_gate_ok.jsonl')
        node = self.make_node(
            use_2d=True, scan_intensity_min=500.0,
            laser_in_base=IDENTITY_MOUNT,
            observation_log=log,
            reflector_pairs=[{'code': 0.20, 'name': 'A-1'}],
            pair_landmarks=[{'name': 'A-1', 'x': 3.0, 'y': 0.0}],
            scan_landmark_gate=2.0)
        node.pose_cb(self.module.PoseStamped(0.0, 0.0, 0.0, t=10.0))
        node.scan_cb(self._make_scan_pair())
        rows = read_jsonl(log)
        self.assertEqual(1, len(rows))
        self.assertEqual('A-1', rows[0]['key'])

    def test_scan_2d_absolute_fix_can_publish_with_untrusted_yaw(self):
        node = self.make_node(
            use_2d=True, scan_intensity_min=500.0,
            laser_in_base=IDENTITY_MOUNT,
            observation_log='',
            reflector_pairs=[{'code': 0.20, 'name': 'A-1'}],
            pair_landmarks=[{'name': 'A-1', 'x': 3.0, 'y': 0.0,
                             'yaw': math.pi / 2.0}],
            scan_landmark_gate=2.0,
            publish_absolute=True,
            absolute_sources='2d',
            single_pair_yaw_sigma=0.25)
        node.pose_cb(self.module.PoseStamped(0.0, 0.0, 0.0, t=10.0))
        node.scan_cb(self._make_scan_pair())
        fixes = [m for (topic, m) in self.rospy.published
                 if topic == '/absolute_pose_reflector_pair']
        self.assertEqual(1, len(fixes))
        self.assertGreaterEqual(fixes[0].pose.covariance[35], 0.25 * 0.25)

    def test_does_not_record_pairs_that_match_no_code(self):
        log = os.path.join(self.tmp, 'obs.jsonl')
        node = self.make_node(observation_log=log,
                              reflector_pairs=[{'code': 0.20, 'name': 'A-1'}])
        pts = [(3.0, 0.0, 0.0, 200.0)] * 5 + [(3.0, 0.35, 0.0, 200.0)] * 5
        node.cloud_cb(self.cloud(pts, 10.0))
        self.assertEqual([], read_jsonl(log))

    def test_absolute_fix_needs_pose_and_landmarks(self):
        node = self.make_node(
            observation_log='',
            reflector_pairs=[{'code': 0.20, 'name': 'A-1'}],
            publish_absolute=True,
            pair_landmarks=[{'name': 'A-1', 'x': 10.0, 'y': 0.0, 'yaw': 0.0}])
        pts = [(3.0, 0.0, 0.0, 200.0)] * 5 + [(3.0, 0.20, 0.0, 200.0)] * 5
        node.cloud_cb(self.cloud(pts, 10.0))          # 没有位姿 -> 不发
        self.assertEqual([], [t for (t, _) in self.rospy.published
                              if t == '/absolute_pose_reflector_pair'])

    def test_absolute_fix_recovers_pose_from_one_pair(self):
        node = self.make_node(
            observation_log='',
            reflector_pairs=[{'code': 0.20, 'name': 'A-1'}],
            publish_absolute=True,
            sigma_xy=0.05,
            pair_landmarks=[{'name': 'A-1', 'x': 10.0, 'y': 0.0, 'yaw': 0.0}])
        pose = (8.0, 2.0, 0.10)
        node.pose_cb(self.module.PoseStamped(*pose, t=10.0))
        # 由真值位姿生成 body 系板对: 质心 + 0.20m 轴
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = 10.0 - pose[0], 0.0 - pose[1]
        bx, by = c * dx + s * dy, -s * dx + c * dy
        ay = canonical_axis(math.cos(-pose[2]), math.sin(-pose[2]))
        ax, ay2 = math.cos(ay) * 0.1, math.sin(ay) * 0.1
        pts = ([(bx - ax, by - ay2, 0.0, 200.0)] * 5
               + [(bx + ax, by + ay2, 0.0, 200.0)] * 5)
        node.cloud_cb(self.cloud(pts, 10.0))
        fix = [m for (t, m) in self.rospy.published
               if t == '/absolute_pose_reflector_pair']
        self.assertEqual(1, len(fix))
        msg = fix[0]
        self.assertAlmostEqual(pose[0], msg.pose.pose.position.x, places=3)
        self.assertAlmostEqual(pose[1], msg.pose.pose.position.y, places=3)
        yaw = math.atan2(2.0 * msg.pose.pose.orientation.w * msg.pose.pose.orientation.z,
                         1.0 - 2.0 * msg.pose.pose.orientation.z ** 2)
        self.assertAlmostEqual(pose[2], yaw, places=3)
        # 一对 20cm 板: yaw 必须按弱观测标注, 不能装作很准
        self.assertGreater(msg.pose.covariance[35], 0.04)

    def _make_scan_blobs(self, points, t=10.0):
        n = 1000
        amin = -2.18
        inc = 0.00436325
        ranges = [20.0] * n
        intens = [50.0] * n
        for (x, y) in points:
            r = math.hypot(x, y)
            ang = math.atan2(y, x)
            c = int(round((ang - amin) / inc))
            for i in range(c - 3, c + 4):
                if 0 <= i < n:
                    ranges[i] = r
                    intens[i] = 1000.0
        return self.module.LaserScan(ranges, intens, t=t,
                                     angle_min=amin, angle_max=2.18,
                                     angle_increment=inc)

    def _board_node(self, **extra):
        params = dict(
            use_2d=True, scan_intensity_min=500.0,
            laser_in_base=IDENTITY_MOUNT,
            observation_log='', reflector_pairs=[],
            publish_absolute=True, absolute_topic='/absolute_pose',
            absolute_sources='2d',
            board_landmarks=[{'name': 'L1', 'x': 10.0, 'y': 0.0},
                             {'name': 'L2', 'x': 10.0, 'y': 4.0}],
            board_min_boards=2, board_max_rms=0.25)
        params.update(extra)
        return self.make_node(**params)

    def _board_fixes(self):
        return [m for (topic, m) in self.rospy.published
                if topic == '/absolute_pose']

    def test_board_fix_requires_two_boards_when_configured(self):
        # 真值位姿 (8,2,0): 两块贴纸 body 坐标 (2,-2)/(2,2); 当前位姿偏 0.5m.
        node = self._board_node()
        node.pose_cb(self.module.PoseStamped(7.5, 2.0, 0.0, t=10.0))
        node.scan_cb(self._make_scan_blobs([(2.0, -2.0), (2.0, 2.0)]))
        fixes = self._board_fixes()
        self.assertEqual(1, len(fixes))
        self.assertAlmostEqual(8.0, fixes[0].pose.pose.position.x, delta=0.05)
        self.assertAlmostEqual(2.0, fixes[0].pose.pose.position.y, delta=0.05)
        self.assertLess(fixes[0].pose.covariance[35], 0.01)

    def test_board_fix_rejects_single_board_when_min_two(self):
        node = self._board_node(board_min_boards=2)
        node.pose_cb(self.module.PoseStamped(8.0, 2.0, 0.0, t=10.0))
        # 只有 L1 可见 -> n_boards=1, 应被 board_min_boards 拦下
        node.scan_cb(self._make_scan_blobs([(2.0, -2.0)]))
        self.assertEqual([], self._board_fixes())

    def test_board_fix_filters_normal_incidence_glint(self):
        # 贴纸正好在正横方向 (激光系 x≈0): 是镜面正反射伪影, 不用于注入
        node = self._board_node(
            board_landmarks=[{'name': 'G', 'x': 0.0, 'y': 3.0}],
            board_min_boards=1)
        node.pose_cb(self.module.PoseStamped(0.0, 0.0, 0.0, t=10.0))
        node.scan_cb(self._make_scan_blobs([(0.0, 3.0)]))
        self.assertEqual([], self._board_fixes())

    def test_board_fix_rejects_high_residual_geometry(self):
        # 两块贴纸间距被急转/畸变压缩 (2.8m vs 已知 4m): 解算 rms 超限
        node = self._board_node(board_max_rms=0.25)
        node.pose_cb(self.module.PoseStamped(8.0, 2.0, 0.0, t=10.0))
        node.scan_cb(self._make_scan_blobs([(2.0, -1.4), (2.0, 1.4)]))
        self.assertEqual([], self._board_fixes())


if __name__ == '__main__':
    unittest.main()
