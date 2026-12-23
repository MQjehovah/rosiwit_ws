#!/usr/bin/env python
# -*- coding: utf-8 -*-
# 反光板绝对定位 / 自动标定节点 (T1)
#
# 两种模式 (param ~mode):
#   locate    (默认) 用当前位姿把检测到的反光板转到 map 系, 与已知反光板匹配,
#             求修正 C, 发布 C ∘ 当前位姿 到 /absolute_pose。
#   calibrate 定位正确时, 把检测到的反光板转到 map 系并聚类, 自动输出稳定坐标,
#             直接填进 config/reflector.yaml, **不需要人工量 xy**。
#
# 为什么需要位姿: 雷达点云是 lidar 系 (安装 pitch 39.37°), 不能直接取 x,y。
# 变换链: lidar -> base_footprint (静态外参, 见 lidar_in_base) -> map (curr_localization_pose)。
# locate 模式下用"当前位姿"只做坐标搬运, 匹配结果 C 是绝对修正, 不会自证。
#
# 观测来源 (param ~source):
#   cloud (默认) 3D 雷达 /vanjee_points722 (intensity 阈值 + 3D 聚类)
#   scan         2D 激光 /scan (LaserScan intensities 阈值 + 相邻光束聚类);
#                现场反光贴 2D 激光回波饱和 (1000), 普通面 <=~100, 检测更稳.
#                laser 系 -> base_footprint 用 scan_in_base 外参.
import math
import itertools
import os
import sys
import rospy
import numpy as np
from sensor_msgs.msg import PointCloud2, LaserScan
import sensor_msgs.point_cloud2 as pc2
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from reflector_map_config import (load_map_reflector_config, map_dir_from_path,
                                  map_id_from_dir)


def rpy_to_R(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def deg2rad(d):
    return d * math.pi / 180.0


class ReflectorNode(object):
    def __init__(self):
        p = rospy.get_param('~')
        self.mode = str(p.get('mode', 'locate'))
        self.calibrate = (self.mode == 'calibrate')
        self.source = str(p.get('source', 'cloud')).strip().lower()
        if self.source not in ('cloud', 'scan'):
            rospy.logwarn('[reflector] unknown source "%s" -> cloud', self.source)
            self.source = 'cloud'
        self.cloud_topic = p.get('cloud_topic', '/vanjee_points722')
        self.scan_topic = p.get('scan_topic', '/scan')
        self.pose_topic = p.get('pose_topic', '/curr_localization_pose')
        self.frame = p.get('frame', 'map')
        self.absolute_topic = p.get('absolute_topic', '/absolute_pose')
        # ---- 多地图/多楼层: 反光贴坐标按当前地图目录隔离 ----
        # SLAM 切图成功后发布当前地图路径 (map.yaml / map.pcd / 目录均可);
        # 本节点据此加载 <map_dir>/reflectors.yaml, 换图时旧图反光贴立即失效.
        self.map_dir_topic = p.get('map_dir_topic', '/slam/current_map_dir')
        self.current_map_dir = str(p.get('current_map_dir', ''))
        self.map_dir = ''
        self.map_aware = False

        # ---- 检测参数 (现场标定) ----
        self.intensity_min = float(p.get('intensity_min', 100.0))
        self.link_dist = float(p.get('cluster_link_dist', 0.20))
        self.min_pts = int(p.get('cluster_min_pts', 3))
        self.max_pts = int(p.get('cluster_max_pts', 300))
        self.min_reflectors = int(p.get('min_reflectors', 2))
        self.residual_max = float(p.get('residual_max', 0.20))
        self.sigma_xy = float(p.get('sigma_xy', 0.05))       # 横向 (垂直视线) 标准差 m
        self.sigma_range = float(p.get('sigma_range', 0.15)) # 沿视线 (距离) 标准差 m
        self.sigma_yaw = float(p.get('sigma_yaw', 0.02))     # yaw 标准差 rad
        self.pose_timeout = float(p.get('pose_timeout', 1.0))
        # 近距固定反光: 实机 14004361 雷达系 ±0.12m 处每帧两个高强簇 (7/11 点), 不是场景
        # 反光板。距雷达小于 min_range 的点不参与检测。
        self.min_range = float(p.get('min_range', 0.3))
        # 关联门限 (2026-12-05): 2 点刚体配准对任意 2 点恒零残差, 穷举全部已知反光板会
        # 配到远处同几何的反光板对 (bag 回放: 残差 0.06m 但修正量 30~100m, 全是假匹配)。
        #   max_match_range    只关联当前位姿该距离内的已知反光板
        #   max_correction     绝对位姿相对当前位姿的平移修正上限 (m), 超过丢弃
        #   max_correction_deg yaw 修正上限 (deg)
        self.max_match_range = float(p.get('max_match_range', 20.0))
        self.max_correction = float(p.get('max_correction', 10.0))
        self.max_correction_deg = float(p.get('max_correction_deg', 20.0))

        # ---- 2D 激光 (/scan) 检测参数 (source: scan) ----
        self.scan_intensity_min = float(p.get('scan_intensity_min', 200.0))
        self.scan_cluster_min_pts = int(p.get('scan_cluster_min_pts', 1))
        sb = p.get('scan_in_base', {}) or {}
        self.scan_x = float(sb.get('x', 0.470))
        self.scan_y = float(sb.get('y', 0.0))
        self.scan_yaw = float(sb.get('yaw', 0.0))

        # ---- lidar -> base_footprint 静态外参 (URDF: base_link->lidar + base_footprint z=0.07) ----
        lb = p.get('lidar_in_base', {}) or {}
        self.R_lb = rpy_to_R(deg2rad(float(lb.get('roll', 39.37))),
                             deg2rad(float(lb.get('pitch', 1.13))),
                             deg2rad(float(lb.get('yaw', 89.9))))
        self.t_lb = np.array([float(lb.get('x', 0.4145)),
                              float(lb.get('y', 0.0193)),
                              float(lb.get('z', 0.9844))])

        # ---- 已知反光板 (map 系) ----
        self.known = []
        for r in p.get('reflectors', []):
            self.known.append((float(r['x']), float(r['y'])))

        # ---- 标定模式 ----
        self.calib_dist = float(p.get('calib_cluster_dist', 0.5))
        self.calib_min_obs = int(p.get('calib_min_obs', 20))
        self.calib_max_std = float(p.get('calib_max_std', 0.15))
        self.calib_min_interval = float(p.get('calib_min_interval', 0.3))
        self.calib_report_sec = float(p.get('calib_report_sec', 5.0))
        self.output_yaml = p.get('output_yaml', '~/.ros/reflector_calib.yaml')
        self.clusters = []          # [{sx,sy,sxx,syy,n}]
        self._last_report = 0.0
        self._last_det = 0.0

        self.pose = None            # (x, y, yaw, stamp)
        self.pub = rospy.Publisher(self.absolute_topic, PoseWithCovarianceStamped, queue_size=2)
        rospy.Subscriber(self.pose_topic, PoseStamped, self.pose_cb, queue_size=2)
        rospy.Subscriber(self.map_dir_topic, String, self.map_dir_cb, queue_size=2)
        if self.source == 'scan':
            rospy.Subscriber(self.scan_topic, LaserScan, self.scan_cb, queue_size=2)
        else:
            rospy.Subscriber(self.cloud_topic, PointCloud2, self.cloud_cb, queue_size=2)
        rospy.on_shutdown(self.save_calib)
        if self.current_map_dir:
            self.set_map_dir(self.current_map_dir)
        if self.source == 'scan':
            rospy.loginfo('[reflector] mode=%s source=scan known=%d intensity>=%.0f scan=%s pose=%s',
                          self.mode, len(self.known), self.scan_intensity_min,
                          self.scan_topic, self.pose_topic)
        else:
            rospy.loginfo('[reflector] mode=%s source=cloud known=%d intensity>=%.0f cloud=%s pose=%s',
                          self.mode, len(self.known), self.intensity_min,
                          self.cloud_topic, self.pose_topic)

    # ---------- 输入 ----------
    def pose_cb(self, msg):
        q = msg.pose.orientation
        self.pose = (msg.pose.position.x, msg.pose.position.y, yaw_of(q), msg.header.stamp.to_sec())

    def map_dir_cb(self, msg):
        self.set_map_dir(getattr(msg, 'data', ''))

    def set_map_dir(self, path):
        """切换当前地图: 只加载该地图目录自己的反光贴; 空路径 = 换图中, 禁止发布."""
        d = map_dir_from_path(path)
        self.map_aware = True
        self.map_dir = d
        if not d:
            self.known = []
            rospy.logwarn('[reflector] map switch: reflectors disabled until map ready')
            return
        cfg = load_map_reflector_config(d)
        self.known = cfg['reflectors']
        if self.known:
            rospy.loginfo('[reflector] map=%s loaded %d reflectors from %s',
                          cfg['map_id'], len(self.known), cfg['config_path'])
        else:
            rospy.logwarn('[reflector] map=%s has no reflectors config (%s); '
                          'absolute fixes disabled', cfg['map_id'],
                          cfg['config_path'] or os.path.join(d, 'reflectors.yaml'))

    def detect(self, msg):
        """强度阈值 + 3D 邻接聚类 -> lidar 系质心列表 (numpy + 网格并查集)"""
        try:
            import numpy as np
            np.seterr(invalid='ignore')
        except Exception:
            return self._detect_py(msg)
        fields = getattr(msg, 'fields', None)
        if fields is None:
            return self._detect_py(msg)
        fields = dict((f.name, f) for f in fields)
        for k in ('x', 'y', 'z', 'intensity'):
            if k not in fields:
                return []
        try:
            step = int(msg.point_step)
            n = int(msg.width) * int(msg.height)
        except AttributeError:
            return self._detect_py(msg)
        if step <= 0 or n <= 0:
            return []
        try:
            dt = np.dtype({
                'names': ['x', 'y', 'z', 'i'],
                'formats': ['<f4', '<f4', '<f4', '<f4'],
                'offsets': [fields['x'].offset, fields['y'].offset,
                            fields['z'].offset, fields['intensity'].offset],
                'itemsize': step,
            })
            arr = np.frombuffer(msg.data, dtype=dt, count=min(n, len(msg.data) // step))
        except Exception as e:
            rospy.logwarn_throttle(5.0, '[reflector] numpy parse: %s', e)
            return self._detect_py(msg)
        x = arr['x'].astype(np.float64)
        y = arr['y'].astype(np.float64)
        z = arr['z'].astype(np.float64)
        it = arr['i'].astype(np.float64)
        r2 = x * x + y * y + z * z
        m = np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & (it >= self.intensity_min)
        if self.min_range > 0:
            m &= r2 >= self.min_range * self.min_range
        pts = np.column_stack((x[m], y[m], z[m]))
        nn = pts.shape[0]
        if nn < self.min_pts:
            return []
        link = self.link_dist
        keys = np.floor(pts / link).astype(np.int64)
        cells = {}
        for i in range(nn):
            k = (keys[i, 0], keys[i, 1], keys[i, 2])
            cells.setdefault(k, []).append(i)
        parent = list(range(nn))

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        def union(i, j):
            ri, rj = find(i), find(j)
            if ri != rj:
                parent[ri] = rj

        l2 = link * link

        # 同格内的点必须按距离互连: 格边长 = link_dist, 同格最远可达 link*sqrt(3),
        # 所以不能"同格即同簇"。2026-12-09 修复: 之前只在相邻格之间并查集, 整个簇落
        # 在一个格子里时会退化成单点、再被 min_pts 全部滤掉 (约一半帧丢检测)。
        for ids in cells.values():
            for a in range(len(ids)):
                pa = pts[ids[a]]
                for b in range(a + 1, len(ids)):
                    pb = pts[ids[b]]
                    ddx = pa[0] - pb[0]
                    ddy = pa[1] - pb[1]
                    ddz = pa[2] - pb[2]
                    if ddx * ddx + ddy * ddy + ddz * ddz <= l2:
                        union(ids[a], ids[b])

        # 相邻格: 每对格只处理一次 (半邻域)
        for (kx, ky, kz), ids in cells.items():
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        if (dx, dy, dz) <= (0, 0, 0):
                            continue
                        other = cells.get((kx + dx, ky + dy, kz + dz))
                        if not other:
                            continue
                        for i in ids:
                            pi = pts[i]
                            for j in other:
                                pj = pts[j]
                                ddx = pi[0] - pj[0]
                                ddy = pi[1] - pj[1]
                                ddz = pi[2] - pj[2]
                                if ddx * ddx + ddy * ddy + ddz * ddz <= l2:
                                    union(i, j)
        groups = {}
        for i in range(nn):
            groups.setdefault(find(i), []).append(i)
        out = []
        for ids in groups.values():
            if len(ids) < self.min_pts or len(ids) > self.max_pts:
                continue
            out.append(tuple(pts[ids].mean(axis=0)))
        return out

    def _detect_py(self, msg):
        """原 Python 版（numpy 不可用时回退）"""
        pts = []
        r2_min = self.min_range * self.min_range
        try:
            gen = pc2.read_points(msg, field_names=('x', 'y', 'z', 'intensity'),
                                  skip_nans=True)
            for p in gen:
                if p[3] < self.intensity_min:
                    continue
                if r2_min > 0.0 and p[0] * p[0] + p[1] * p[1] + p[2] * p[2] < r2_min:
                    continue
                pts.append((p[0], p[1], p[2]))
        except Exception as e:
            rospy.logwarn_throttle(5.0, '[reflector] read_points: %s', e)
            return []
        if not pts:
            return []
        n = len(pts)
        parent = list(range(n))

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        l2 = self.link_dist * self.link_dist
        for i in range(n):
            xi, yi, zi = pts[i]
            for j in range(i + 1, n):
                xj, yj, zj = pts[j]
                dx, dy, dz = xi - xj, yi - yj, zi - zj
                if dx * dx + dy * dy + dz * dz <= l2:
                    ri, rj = find(i), find(j)
                    if ri != rj:
                        parent[ri] = rj
        groups = {}
        for i in range(n):
            groups.setdefault(find(i), []).append(pts[i])
        out = []
        for g in groups.values():
            if len(g) < self.min_pts or len(g) > self.max_pts:
                continue
            k = float(len(g))
            out.append((sum(q[0] for q in g) / k,
                        sum(q[1] for q in g) / k,
                        sum(q[2] for q in g) / k))
        return out

    def detect_scan(self, msg):
        """2D 激光强度阈值 + 相邻光束聚类 -> laser 系 (x,y) 质心列表"""
        ranges = getattr(msg, 'ranges', None)
        ints = getattr(msg, 'intensities', None)
        if not ranges or not ints or len(ranges) != len(ints):
            return []
        try:
            inc = float(msg.angle_increment)
            amin = float(msg.angle_min)
            rmin = max(float(msg.range_min), self.min_range)
            rmax = float(msg.range_max)
        except Exception:
            return []
        if not (inc > 0.0) or not (rmax > rmin):
            return []
        out = []
        cur = []

        def flush():
            if len(cur) < self.scan_cluster_min_pts:
                return
            sx = sy = 0.0
            for idx, r in cur:
                a = amin + idx * inc
                sx += r * math.cos(a)
                sy += r * math.sin(a)
            k = float(len(cur))
            out.append((sx / k, sy / k))

        for i, (r, it) in enumerate(zip(ranges, ints)):
            try:
                r = float(r)
                it = float(it)
            except Exception:
                r = float('nan')
                it = 0.0
            ok = (it >= self.scan_intensity_min and
                  not math.isnan(r) and not math.isinf(r) and
                  r >= rmin and r <= rmax)
            if ok:
                cur.append((i, r))
            else:
                if cur:
                    flush()
                    cur = []
        if cur:
            flush()
        return out

    def to_base(self, p):
        """传感器系点 -> base_footprint 系 (x,y)"""
        if self.source == 'scan':
            x, y = float(p[0]), float(p[1])
            c, s = math.cos(self.scan_yaw), math.sin(self.scan_yaw)
            return (c * x - s * y + self.scan_x, s * x + c * y + self.scan_y)
        b = self.R_lb.dot(np.array(p, dtype=float)) + self.t_lb
        return (float(b[0]), float(b[1]))

    def to_map(self, p):
        """传感器系点 -> map 系 (x,y); 忽略 z"""
        b = self.to_base(p)
        x, y, yaw, _ = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        return (c * b[0] - s * b[1] + x, s * b[0] + c * b[1] + y)

    # ---------- 配准 (已知 -> 检测) ----------
    @staticmethod
    def solve(k, d):
        """2D 刚体配准: k 对齐到 d, 返回 (rx, ry, yaw, rms)"""
        n = float(len(k))
        kx = sum(a[0] for a in k) / n
        ky = sum(a[1] for a in k) / n
        dx = sum(a[0] for a in d) / n
        dy = sum(a[1] for a in d) / n
        s1 = s2 = 0.0
        for (ka, kb), (da, db) in zip(k, d):
            ka -= kx; kb -= ky
            da -= dx; db -= dy
            s1 += ka * da + kb * db
            s2 += ka * db - kb * da
        yaw = math.atan2(s2, s1)
        c, s = math.cos(yaw), math.sin(yaw)
        rx = dx - (c * kx - s * ky)
        ry = dy - (s * kx + c * ky)
        res = 0.0
        for (ka, kb), (da, db) in zip(k, d):
            ex = c * ka - s * kb + rx - da
            ey = s * ka + c * kb + ry - db
            res += ex * ex + ey * ey
        return rx, ry, yaw, math.sqrt(res / max(1, n))

    def match(self, det_map):
        """穷举关联, 返回把**检测点对齐到已知点**的最优 C (rx, ry, yaw, rms, bearing) 或 None

        方向约定: 检测点是用"当前位姿"搬到 map 系的, 带着当前位姿的误差 E;
        C = E^-1, 所以绝对位姿 = C ∘ 当前位姿。
        bearing: 估计的绝对位姿 (C ∘ 当前位姿) 到匹配反光板均值的视线方向 (map 系) ——
        该方向靠距离约束, 比横向弱, 用于输出各向异性协方差。
        (2026-12-05 修复: 之前从修正量 (rx,ry) 起算, 得到的是"地图原点到反光板"的方向,
        与机器人位置无关, 协方差弱轴指向固定错误方向, 融合层信错了方向。)
        门限 (2026-12-05): 已知反光板只取当前位姿 max_match_range 内的; 平移/yaw 修正
        超过 max_correction / max_correction_deg 的关联丢弃; 剩余候选优先点数最多的
        (2 点配准恒零残差, 只有 >=3 点的残差才有一致性意义), 同点数取残差最小。"""
        px, py = self.pose[0], self.pose[1]
        near = [k for k in self.known
                if math.hypot(k[0] - px, k[1] - py) <= self.max_match_range]
        nk = len(near)
        yaw_lim = math.radians(self.max_correction_deg)
        best = None            # (n_pts, rms, (x, y, yaw), kk)
        for r in range(self.min_reflectors, min(len(det_map), nk) + 1):
            for kc in itertools.combinations(range(nk), r):
                for dc in itertools.combinations(range(len(det_map)), r):
                    for perm in itertools.permutations(dc):
                        kk = [near[i] for i in kc]
                        dd = [det_map[i] for i in perm]
                        x, y, yaw, res = self.solve(dd, kk)
                        if res > self.residual_max or abs(yaw) > yaw_lim:
                            continue
                        c, s = math.cos(yaw), math.sin(yaw)
                        dx = c * px - s * py + x - px
                        dy = s * px + c * py + y - py
                        if math.hypot(dx, dy) > self.max_correction:
                            continue
                        if best is None or r > best[0] or (r == best[0] and res < best[1]):
                            best = (r, res, (x, y, yaw), kk)
        if best is None:
            return None
        x, y, yaw = best[2]
        res = best[1]
        # 绝对位姿 = C ∘ 当前位姿; 视线方向从它量到匹配反光板均值。
        c, s = math.cos(yaw), math.sin(yaw)
        est_x = c * px - s * py + x
        est_y = s * px + c * py + y
        bearing = 0.0
        kk = best[3]
        mx = sum(p[0] for p in kk) / len(kk)
        my = sum(p[1] for p in kk) / len(kk)
        if math.hypot(mx - est_x, my - est_y) > 1e-3:
            bearing = math.atan2(my - est_y, mx - est_x)
        return (x, y, yaw, res, bearing)

    # ---------- 主回调 ----------
    def handle_detections(self, det, stamp):
        if self.map_aware and not self.map_dir:
            return                  # 换图中: 旧图反光贴不能继续发布
        t = stamp.to_sec()
        det_map = [self.to_map(p) for p in det]
        if self.calibrate:
            self.accumulate(det_map, t)
            return
        if not self.known or len(det_map) < self.min_reflectors:
            return
        m = self.match(det_map)
        if m is None:
            rospy.loginfo_throttle(5.0, '[reflector] %d det but no gated match',
                                   len(det_map))
            return
        rx, ry, yaw_c, rms, bearing = m
        # 绝对位姿 = C ∘ 当前位姿
        c, s = math.cos(yaw_c), math.sin(yaw_c)
        px, py, pyaw, _ = self.pose
        out_x = c * px - s * py + rx
        out_y = s * px + c * py + ry
        out_yaw = pyaw + yaw_c
        self.publish(out_x, out_y, out_yaw, stamp, rms, bearing)

    def cloud_cb(self, msg):
        if self.source != 'cloud':
            return
        if self.pose is None:
            return
        if msg.header.stamp.to_sec() - self.pose[3] > self.pose_timeout:
            rospy.logwarn_throttle(5.0, '[reflector] pose stale, skip')
            return
        t = msg.header.stamp.to_sec()
        if t - self._last_det < 0.18:      # 5 Hz 足够, 省 CPU
            return
        self._last_det = t
        det = self.detect(msg)
        if not det:
            return
        self.handle_detections(det, msg.header.stamp)

    def scan_cb(self, msg):
        if self.source != 'scan':
            return
        if self.pose is None:
            return
        if msg.header.stamp.to_sec() - self.pose[3] > self.pose_timeout:
            rospy.logwarn_throttle(5.0, '[reflector] pose stale, skip')
            return
        t = msg.header.stamp.to_sec()
        if t - self._last_det < 0.18:      # 5 Hz 足够, 省 CPU
            return
        self._last_det = t
        det = self.detect_scan(msg)
        if not det:
            return
        self.handle_detections(det, msg.header.stamp)

    def publish(self, x, y, yaw, stamp, rms, bearing=0.0):
        m = PoseWithCovarianceStamped()
        m.header.stamp = stamp
        m.header.frame_id = self.frame
        m.pose.pose.position.x = x
        m.pose.pose.position.y = y
        m.pose.pose.position.z = 0.0
        m.pose.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = 36 * [0.0]
        # 各向异性 (2026-11-30): 视线方向 (bearing) 靠距离约束, 比横向弱。
        # 融合层只跟随 σ<=sigma_max 的方向, 所以这里把弱方向如实标出来,
        # 避免一次绝对观测把沿廊位置也拽过去。
        var_strong = self.sigma_xy * self.sigma_xy
        var_weak = self.sigma_range * self.sigma_range
        cb, sb = math.cos(bearing), math.sin(bearing)
        cov[0] = var_strong * sb * sb + var_weak * cb * cb
        cov[7] = var_strong * cb * cb + var_weak * sb * sb
        cov[1] = cov[6] = (var_weak - var_strong) * cb * sb
        cov[35] = self.sigma_yaw * self.sigma_yaw
        m.pose.covariance = cov
        self.pub.publish(m)
        rospy.loginfo_throttle(2.0, '[reflector] absolute x=%.3f y=%.3f yaw=%.1fdeg rms=%.3fm',
                               x, y, math.degrees(yaw), rms)

    # ---------- 标定 ----------
    def accumulate(self, pts, now):
        """标定累积: 每个簇最多每 calib_min_interval 秒记一次 (避免 1 秒数据就"合格")"""
        for (x, y) in pts:
            best, bd = None, self.calib_dist * self.calib_dist
            for c in self.clusters:
                d2 = (x - c['sx'] / c['n']) ** 2 + (y - c['sy'] / c['n']) ** 2
                if d2 < bd:
                    best, bd = c, d2
            if best is None:
                self.clusters.append({'sx': x, 'sy': y, 'sxx': x * x, 'syy': y * y,
                                      'n': 1, 't': now})
                continue
            if now - best['t'] < self.calib_min_interval:
                continue          # 同一簇短时间内重复观测不计数
            best['sx'] += x
            best['sy'] += y
            best['sxx'] += x * x
            best['syy'] += y * y
            best['n'] += 1
            best['t'] = now
        if now - self._last_report >= self.calib_report_sec:
            self._last_report = now
            for i, c in enumerate(self.stable(), 1):
                rospy.loginfo('[reflector_calib] R%d x=%.3f y=%.3f obs=%d',
                              i, c[0], c[1], c[2])

    def stable(self):
        """稳定簇: (x, y, n), 按观测次数降序"""
        out = []
        for c in self.clusters:
            n = c['n']
            if n < self.calib_min_obs:
                continue
            nf = float(n)
            mx, my = c['sx'] / nf, c['sy'] / nf
            vx = max(0.0, c['sxx'] / nf - mx * mx)
            vy = max(0.0, c['syy'] / nf - my * my)
            if math.sqrt(vx + vy) > self.calib_max_std:
                continue
            out.append((mx, my, n))
        out.sort(key=lambda t: -t[2])
        return out

    def save_calib(self):
        if not self.calibrate:
            return
        pts = self.stable()
        if self.map_aware and self.map_dir:
            path = os.path.join(self.map_dir, 'reflectors.yaml')
        else:
            path = os.path.expanduser(self.output_yaml)
        d = os.path.dirname(path)
        if d and not os.path.isdir(d):
            try:
                os.makedirs(d)
            except Exception:
                pass
        try:
            with open(path, 'w') as f:
                f.write('# 自动标定结果 (reflector mode=calibrate)\n')
                if self.map_aware and self.map_dir:
                    f.write('# map_id: %s\n' % map_id_from_dir(self.map_dir))
                f.write('# 用法: 复制 reflectors 到 config/reflector.yaml, 然后 mode=locate 启动\n')
                if not pts:
                    f.write('# 没有稳定簇 (obs>=%d, std<%.2f)\n' % (self.calib_min_obs, self.calib_max_std))
                f.write('reflectors:\n')
                for (x, y, n) in pts:
                    f.write('  - {x: %.3f, y: %.3f}   # obs=%d\n' % (x, y, n))
            rospy.loginfo('[reflector_calib] saved %d reflectors -> %s', len(pts), path)
        except Exception as e:
            rospy.logerr('[reflector_calib] save failed: %s', e)


def main():
    rospy.init_node('reflector_absolute')
    ReflectorNode()
    rospy.spin()


if __name__ == '__main__':
    main()
