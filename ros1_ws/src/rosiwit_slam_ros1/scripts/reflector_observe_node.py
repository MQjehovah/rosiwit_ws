#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""反光板对观测插件节点 (独立, 不改核心)。

为什么是插件: 核心只负责 SLAM; 反光板对这件事在核心之外, 通过自己的话题接入。
  - 不 import 核心节点, 不被核心 import
  - 只订点云 (+ 可选位姿), 只发自己的话题
  - 关掉这个节点, 核心行为完全不变

功能
  1. 强度聚类 -> 按中心间距认板对 (10/20/30/40cm 就是 ID, 不用位姿)
  2. 观测账本: base_footprint 系的 (x,y,z,yaw,sep), 追加写 JSONL
     -> 后端重优化改了位姿, 后处理重算一次坐标即可, 不会留在旧误差上
  3. 可选绝对位姿: 用已知板对做配准, 发到独立话题 (默认关闭)

启动:
  roslaunch rosiwit_slam_ros1 reflector_observe.launch
  rosrun  rosiwit_slam_ros1 reflector_observe_node.py _observation_log:=/tmp/a.jsonl
"""
import json
import math
import os
import sys

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from reflector_pairs import (BoardMatcher, ObservationLog, PairDetector,
                             PairMatcher, cluster_centroids, make_observation,
                             pair_to_body, rotate, scan_to_xyz)
from reflector_map_config import (load_map_reflector_config, map_dir_from_path,
                                  map_id_from_dir)


def rpy_to_R(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def deg2rad(d):
    return d * math.pi / 180.0


def as_bool(v):
    """roslaunch 的 _publish_absolute:=false 是字符串, bool('false') 会是 True。"""
    if isinstance(v, str):
        return v.strip().lower() in ('1', 'true', 'yes', 'on')
    return bool(v)


class ReflectorObserveNode(object):
    def __init__(self):
        p = rospy.get_param('~')
        self.cloud_topic = p.get('cloud_topic', '/vanjee_points722')
        self.scan_topic = p.get('scan_topic', '/scan')
        self.use_3d = as_bool(p.get('use_3d', True))
        self.use_2d = as_bool(p.get('use_2d', False))
        self.pose_topic = p.get('pose_topic', '/curr_localization_pose')
        self.frame = p.get('frame', 'map')
        # ---- 多地图/多楼层: 反光贴坐标按当前地图目录隔离 ----
        self.map_dir_topic = p.get('map_dir_topic', '/slam/current_map_dir')
        self.current_map_dir = str(p.get('current_map_dir', ''))
        self.map_dir = ''
        self.map_aware = False
        self.rate = float(p.get('rate', 5.0))
        self.pose_timeout = float(p.get('pose_timeout', 1.0))

        # ---- 检测参数 (与核心同一套物理量, 但独立实现) ----
        self.intensity_min = float(p.get('intensity_min', 150.0))
        self.link_dist = float(p.get('cluster_link_dist', 0.20))
        self.min_pts = int(p.get('cluster_min_pts', 3))
        self.max_pts = int(p.get('cluster_max_pts', 300))
        self.min_range = float(p.get('min_range', 0.3))

        lb = p.get('lidar_in_base', {}) or {}
        self.R_lb = rpy_to_R(deg2rad(float(lb.get('roll', 39.37))),
                             deg2rad(float(lb.get('pitch', 1.13))),
                             deg2rad(float(lb.get('yaw', 89.9))))
        self.t_lb = (float(lb.get('x', 0.4145)), float(lb.get('y', 0.0193)),
                     float(lb.get('z', 0.9844)))

        # ---- 2D 激光 (LaserScan, frame=laser; 14004361 实测 TF) ----
        l2 = p.get('laser_in_base', {}) or {}
        self.L2_R_lb = rpy_to_R(deg2rad(float(l2.get('roll', 0.0))),
                                deg2rad(float(l2.get('pitch', 0.0))),
                                deg2rad(float(l2.get('yaw', 0.0))))
        self.L2_t_lb = (float(l2.get('x', 0.470)), float(l2.get('y', 0.0)),
                        float(l2.get('z', 0.185)))
        self.scan_intensity_min = float(p.get('scan_intensity_min', 800.0))
        self.scan_min_range = float(p.get('scan_min_range', 0.3))
        self.scan_max_range = float(p.get('scan_max_range', 25.0))
        self.scan_link_dist = float(p.get('scan_cluster_link_dist',
                                          p.get('cluster_link_dist', 0.20)))
        self.scan_min_pts = int(p.get('scan_cluster_min_pts',
                                      p.get('cluster_min_pts', 3)))
        self.scan_max_pts = int(p.get('scan_cluster_max_pts',
                                      p.get('cluster_max_pts', 300)))
        self.scan_cluster_max_extent = float(
            p.get('scan_cluster_max_extent', 0.25))
        self.scan_landmark_gate = float(p.get('scan_landmark_gate', 0.0))
        srcs = str(p.get('absolute_sources', '2d,3d'))
        self.absolute_sources = set(
            [s.strip().lower() for s in srcs.split(',') if s.strip()])
        self.single_pair_yaw_sigma = float(
            p.get('single_pair_yaw_sigma', 0.0))

        # ---- 板对: 间距编码 = 身份 (2D/3D 共用同套编码) ----
        codes = []
        for c in (p.get('reflector_pairs', []) or []):
            code = float(c['code'])
            name = str(c.get('name') or ('P%.2f' % code))
            codes.append((code, name))
        tol = float(p.get('pair_tolerance', 0.035))
        pair_max_range = float(p.get('pair_max_range', 12.0))
        pair_dz_max = float(p.get('pair_dz_max', 0.15))
        self.detector = PairDetector(codes, tol=tol, dz_max=pair_dz_max,
                                     max_range=pair_max_range)
        self.detector_2d = PairDetector(
            codes, tol=float(p.get('scan_pair_tolerance', tol)),
            dz_max=float(p.get('scan_pair_dz_max', pair_dz_max)),
            max_range=float(p.get('scan_pair_max_range', pair_max_range)))

        self.sigma_xy = float(p.get('sigma_xy', 0.05))
        self.sigma_range = float(p.get('sigma_range', 0.15))
        self._pair_match_kw = dict(
            max_range=float(p.get('max_match_range', 20.0)),
            max_correction=float(p.get('max_correction', 10.0)),
            max_correction_deg=float(p.get('max_correction_deg', 20.0)),
            sigma_xy=self.sigma_xy,
            sigma_yaw_min=float(p.get('sigma_yaw_min', 0.02)))
        self._board_match_kw = dict(
            assoc_gate=float(p.get('board_assoc_gate', 3.0)),
            max_correction=float(p.get('board_max_correction', 3.0)),
            max_correction_deg=float(p.get('board_max_correction_deg', 10.0)),
            sigma_xy=float(p.get('board_sigma_xy', 0.08)),
            sigma_yaw_min=float(p.get('sigma_yaw_min', 0.02)))
        self._base_pair_landmarks = p.get('pair_landmarks', []) or []
        self._base_board_landmarks = p.get('board_landmarks', []) or []
        self._base_use_boards = as_bool(p.get('use_boards', bool(self._base_board_landmarks)))
        self.board_min_range = float(p.get('board_min_range', 1.2))
        self.board_max_range = float(p.get('board_max_range', 25.0))
        # 2D 镜面正反射: 光束垂直于光面时高强簇落在正横方向 (激光系 x≈0),
        # 随车移动像"滑动反光贴" (回放中近墙 body x≈0.5、远墙同); 真贴纸不会长期停在正横.
        self.board_min_abs_x = float(p.get('board_min_abs_x', 0.30))
        # 单板只能靠当前航向做平移修正; 当前航向有偏差时远墙反光贴会把沿廊位置
        # 拉偏 (回放实测单板修正 -0.33m, 多板强解算 ~0.0m). 默认要求 >=2 块联立.
        self.board_min_boards = int(p.get('board_min_boards', 1))
        # 多板联立解算残差上限: 车辆急转/扫描畸变时板对间距会短暂变形 (回放 623s 残差 0.6m),
        # 这类帧直接丢弃, 不用错误几何去拉位姿.
        self.board_max_rms = float(p.get('board_max_rms', 0.0))
        self.landmarks = {}
        self.matcher = None
        self.board_matcher = None
        self.use_boards = False
        self._apply_landmarks(self._base_pair_landmarks,
                              self._base_board_landmarks,
                              use_boards=self._base_use_boards)
        # 离雷达太近的高强簇是车体自反射 (回放实测 3D pair ~0.5m, 2D ~0.55m), 不是墙面反光贴.
        self.min_pair_range = float(p.get('min_pair_range', 0.8))

        # ---- 观测账本 ----
        self.session = str(p.get('session', ''))
        self.obs_min_interval = float(p.get('observation_min_interval', 0.2))
        self.log = ObservationLog(p.get('observation_log', ''))
        self._last_obs = {}

        # ---- 输出 ----
        self.publish_absolute = as_bool(p.get('publish_absolute', False))
        # 旧板对(间距编码)注入在 14004361 上仍不稳定, 可单独停用, 让 board_landmarks 接管.
        self.publish_pair_fixes = as_bool(p.get('publish_pair_fixes', True))
        self.absolute_topic = p.get('absolute_topic', '/absolute_pose_reflector_pair')
        self.pub_obs = rospy.Publisher(p.get('observation_topic',
                                             '/reflector_observations'),
                                       String, queue_size=20)
        self.pub_abs = None
        if self.publish_absolute:
            self.pub_abs = rospy.Publisher(self.absolute_topic,
                                           PoseWithCovarianceStamped, queue_size=2)

        self.pose = None
        self._last_3d = 0.0
        self._last_2d = 0.0
        self._static_checked = False
        if self.use_3d:
            rospy.Subscriber(self.cloud_topic, PointCloud2,
                             self.cloud_cb, queue_size=2)
        if self.use_2d:
            rospy.Subscriber(self.scan_topic, LaserScan,
                             self.scan_cb, queue_size=2)
        rospy.Subscriber(self.pose_topic, PoseStamped, self.pose_cb, queue_size=2)
        rospy.Subscriber(self.map_dir_topic, String, self.map_dir_cb, queue_size=2)
        rospy.on_shutdown(self.shutdown)
        if self.current_map_dir:
            self.reload_map_config(self.current_map_dir)
        rospy.loginfo('[reflector_pair] codes=%s log=%s abs=%s src=%s%s',
                      ', '.join('%s=%.2fm' % (n, c) for (c, n) in codes),
                      self.log.path or '(off)',
                      self.absolute_topic if self.publish_absolute else '(off)',
                      '3d' if self.use_3d else '',
                      '+2d:%s' % self.scan_topic if self.use_2d else '')

    # ---------- 输入 ----------
    def pose_cb(self, msg):
        q = msg.pose.orientation
        self.pose = (msg.pose.position.x, msg.pose.position.y, yaw_of(q),
                     msg.header.stamp.to_sec())

    def map_dir_cb(self, msg):
        self.reload_map_config(getattr(msg, 'data', ''))

    def _apply_landmarks(self, pair_landmarks, board_landmarks, use_boards=None):
        self.pair_landmarks = list(pair_landmarks or [])
        self.board_landmarks = list(board_landmarks or [])
        self.landmarks = {}
        for lm in self.pair_landmarks:
            try:
                self.landmarks[str(lm['name'])] = (float(lm['x']), float(lm['y']))
            except (KeyError, TypeError, ValueError):
                pass
        self.matcher = PairMatcher(self.pair_landmarks, **self._pair_match_kw)
        self.use_boards = bool(self.board_landmarks) if use_boards is None else use_boards
        self.board_matcher = None
        if self.use_boards and self.board_landmarks:
            self.board_matcher = BoardMatcher(self.board_landmarks,
                                              **self._board_match_kw)

    def reload_map_config(self, path):
        """按当前地图目录重载反光贴; 空路径=换图中, 立即停用上一层的反光贴."""
        d = map_dir_from_path(path)
        self.map_aware = True
        self.map_dir = d
        if not d:
            self._apply_landmarks([], [])
            self.session = ''
            rospy.logwarn('[reflector_pair] map switch: landmarks disabled until map ready')
            return
        cfg = load_map_reflector_config(d)
        self._apply_landmarks(cfg['pair_landmarks'], cfg['board_landmarks'])
        self.session = cfg['map_id'] or map_id_from_dir(d)
        if self.landmarks or self.board_matcher:
            rospy.loginfo('[reflector_pair] map=%s landmarks=%d boards=%d from %s',
                          self.session, len(self.landmarks),
                          len(self.board_landmarks), cfg['config_path'])
        else:
            rospy.logwarn('[reflector_pair] map=%s has no landmarks config (%s); '
                          'absolute fixes disabled', self.session,
                          cfg['config_path'] or os.path.join(d, 'reflectors.yaml'))

    def parse_cloud(self, msg):
        """PointCloud2 -> (xyz (N,3), intensity (N,)) ; 缺字段返回 (None, None)。"""
        fields = getattr(msg, 'fields', None)
        if fields is None:
            return None, None
        fields = dict((f.name, f) for f in fields)
        for k in ('x', 'y', 'z', 'intensity'):
            if k not in fields:
                return None, None
        try:
            step = int(msg.point_step)
            n = int(msg.width) * int(msg.height)
        except AttributeError:
            return None, None
        if step <= 0 or n <= 0:
            return None, None
        try:
            dt = np.dtype({
                'names': ['x', 'y', 'z', 'i'],
                'formats': ['<f4', '<f4', '<f4', '<f4'],
                'offsets': [fields['x'].offset, fields['y'].offset,
                            fields['z'].offset, fields['intensity'].offset],
                'itemsize': step,
            })
            arr = np.frombuffer(msg.data, dtype=dt,
                                count=min(n, len(msg.data) // step))
        except Exception as e:
            rospy.logwarn_throttle(5.0, '[reflector_pair] parse: %s', e)
            return None, None
        xyz = np.column_stack((arr['x'], arr['y'], arr['z'])).astype(np.float64)
        return xyz, arr['i'].astype(np.float64)

    # ---------- 主回调 ----------
    def _process_detections(self, xyz, it, R_lb, t_lb, detector,
                            link_dist, min_pts, max_pts, intensity_min,
                            min_range, t, stamp, source, max_extent=None):
        if self.map_aware and not self.map_dir:
            return                      # 换图中: 不记录/不发布上一层的反光贴观测
        clusters = cluster_centroids(
            xyz, it, intensity_min=intensity_min, min_range=min_range,
            link_dist=link_dist, min_pts=min_pts, max_pts=max_pts,
            max_extent=max_extent)
        if source == '2d' and self.board_matcher is not None:
            self._process_board_fix(clusters, R_lb, t_lb, t, stamp)
        if len(clusters) < 2:
            return
        pairs = detector.detect(clusters)
        if not pairs:
            return

        body = [pair_to_body(pr, R_lb, t_lb) for pr in pairs]
        body = [pb for pb in body
                if math.hypot(pb['x'], pb['y']) >= self.min_pair_range]
        if not body:
            return

        # 2D 反光贴: 用已知四端点地标做位置一致性门控, 过滤掉随车移动的
        # 墙面/护栏镜面高反光带误配对. 需要较新的定位位姿.
        if (source == '2d' and self.scan_landmark_gate > 0.0 and
                self.landmarks):
            if (self.pose is None or
                    t - self.pose[3] > self.pose_timeout):
                rospy.loginfo_throttle(
                    30.0, '[reflector_pair] 2d obs skipped: pose stale/unavailable')
                return
            px, py, pyaw = self.pose[0], self.pose[1], self.pose[2]
            cy, sy = math.cos(pyaw), math.sin(pyaw)
            gated = []
            for pb in body:
                lm = self.landmarks.get(pb['name'])
                if lm is None:
                    continue
                wx = px + cy * pb['x'] - sy * pb['y']
                wy = py + sy * pb['x'] + cy * pb['y']
                if math.hypot(wx - lm[0], wy - lm[1]) <= self.scan_landmark_gate:
                    gated.append(pb)
            body = gated
            if not body:
                return

        for pb in body:
            key = (source, pb['name'])
            last = self._last_obs.get(key, -1e9)
            if t - last < self.obs_min_interval:
                continue
            self._last_obs[key] = t
            obs = make_observation(pb, t, self.session, self.sigma_xy,
                                   source=source)
            self.log.write(obs, t)
            self.pub_obs.publish(String(data=json.dumps(obs, ensure_ascii=False,
                                                        sort_keys=True)))

        if not self.publish_absolute or not self.publish_pair_fixes:
            return
        if self.pub_abs is None or self.pose is None:
            return
        if source not in self.absolute_sources:
            return
        if t - self.pose[3] > self.pose_timeout:
            rospy.logwarn_throttle(5.0, '[reflector_pair] pose stale, skip fix')
            return
        fix = self.matcher.match(body, self.pose[:3])
        if fix is None:
            return
        self.publish_fix(fix, stamp, source=source)

    def _process_board_fix(self, clusters, R_lb, t_lb, t, stamp):
        """2D 高强窄簇 -> map 系反光贴地标就近关联 -> 绝对位姿修正."""
        if not clusters:
            return
        if self.map_aware and not self.map_dir:
            return
        if self.board_matcher is None:
            return
        if self.pose is None or t - self.pose[3] > self.pose_timeout:
            rospy.loginfo_throttle(
                30.0, '[reflector_pair] board fix skipped: pose stale/unavailable')
            return
        body_pts = []
        for (cx, cy, cz, cn) in clusters:
            rng = math.hypot(cx, cy)
            if rng < self.board_min_range or rng > self.board_max_range:
                continue
            if abs(cx) < self.board_min_abs_x:
                continue
            b = rotate(R_lb, (cx, cy, cz))
            body_pts.append(dict(x=b[0] + t_lb[0], y=b[1] + t_lb[1],
                                 z=b[2] + t_lb[2]))
        if not body_pts:
            return
        fix = self.board_matcher.match(body_pts, self.pose[:3])
        if fix is None:
            return
        if fix['n_boards'] < self.board_min_boards:
            return
        if self.board_max_rms > 0.0 and fix['rms'] > self.board_max_rms:
            rospy.loginfo_throttle(
                10.0, '[reflector_pair] board fix rejected: rms=%.2f > %.2f',
                fix['rms'], self.board_max_rms)
            return
        self.publish_fix(fix, stamp, source='board')

    def cloud_cb(self, msg):
        t = msg.header.stamp.to_sec()
        if t - self._last_3d < 1.0 / self.rate:
            return
        self._last_3d = t

        xyz, it = self.parse_cloud(msg)
        if xyz is None or xyz.shape[0] == 0:
            return
        self._process_detections(
            xyz, it, self.R_lb, self.t_lb, self.detector,
            self.link_dist, self.min_pts, self.max_pts,
            self.intensity_min, self.min_range, t, msg.header.stamp, '3d')

    def scan_cb(self, msg):
        t = msg.header.stamp.to_sec()
        if t - self._last_2d < 1.0 / self.rate:
            return
        self._last_2d = t
        if not self.use_2d:
            return
        rmin = max(float(msg.range_min), self.scan_min_range)
        rmax = min(float(msg.range_max), self.scan_max_range)
        xyz, it = scan_to_xyz(
            msg.ranges, getattr(msg, 'intensities', None),
            msg.angle_min, msg.angle_increment,
            intensity_min=self.scan_intensity_min,
            min_range=rmin, max_range=rmax)
        if xyz.shape[0] == 0:
            rospy.loginfo_throttle(
                30.0, '[reflector_pair] 2d scan has no valid reflector points '
                      '(intensity_min=%.1f)', self.scan_intensity_min)
            return
        self._process_detections(
            xyz, it, self.L2_R_lb, self.L2_t_lb, self.detector_2d,
            self.scan_link_dist, self.scan_min_pts, self.scan_max_pts,
            self.scan_intensity_min, rmin, t, msg.header.stamp, '2d',
            max_extent=self.scan_cluster_max_extent)

    def publish_fix(self, fix, stamp, source='3d'):
        m = PoseWithCovarianceStamped()
        m.header.stamp = stamp
        m.header.frame_id = self.frame
        m.pose.pose.position.x = fix['x']
        m.pose.pose.position.y = fix['y']
        m.pose.pose.position.z = 0.0
        m.pose.pose.orientation.z = math.sin(fix['yaw'] / 2.0)
        m.pose.pose.orientation.w = math.cos(fix['yaw'] / 2.0)
        cov = 36 * [0.0]
        # 各向异性: 沿视线靠距离约束 (弱), 横向强。与核心 reflector 节点同一约定,
        # 融合层按方向采纳, 不会用一对板的弱 yaw 去硬拽。
        var_strong = fix['sigma_xy'] ** 2
        var_weak = self.sigma_range ** 2
        cb, sb = math.cos(fix['bearing']), math.sin(fix['bearing'])
        cov[0] = var_strong * sb * sb + var_weak * cb * cb
        cov[7] = var_strong * cb * cb + var_weak * sb * sb
        cov[1] = cov[6] = (var_weak - var_strong) * cb * sb
        sig_yaw = fix['sigma_yaw']
        if fix['n_pairs'] < 2 and self.single_pair_yaw_sigma > 0.0:
            # 单对板轴基线只有 0.2~0.5m, yaw 精度远弱于位置; 可选放宽协方差让融合忽略 yaw
            sig_yaw = max(sig_yaw, self.single_pair_yaw_sigma)
        cov[35] = sig_yaw ** 2
        m.pose.covariance = cov
        self.pub_abs.publish(m)
        rospy.loginfo_throttle(
            2.0,
            '[reflector_pair] fix src=%s n=%d x=%.3f y=%.3f yaw=%.2fdeg sig_yaw=%.2fdeg rms=%.3fm',
            source, fix['n_pairs'], fix['x'], fix['y'], math.degrees(fix['yaw']),
            math.degrees(sig_yaw), fix['rms'])

    def shutdown(self):
        self.log.close()


def main():
    rospy.init_node('reflector_observe')
    ReflectorObserveNode()
    rospy.spin()


if __name__ == '__main__':
    main()
