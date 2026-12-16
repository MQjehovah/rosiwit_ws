# -*- coding: utf-8 -*-
"""反光板对 (reflector pair) 纯逻辑库 —— 无 ROS 依赖。

设计原则: 这个库只做计算, 不 import rospy; 节点只是薄薄的胶水。
这样它可以被单元测试、离线回放、以及将来的 C++ 端口逐项对照。

核心思想
--------
反光板两两水平并排, 中心间距 (10/20/30/40 cm) 就是 ID。间距在 **lidar 系**
直接量, 不经过位姿, 所以沿廊漂移再大也不会认错对象 —— 这正是旧实现
(盲配准 + map 系聚类) 在 8 点近距离下撞错、歪 yaw 的根因。

对观测量 = 质心 (2 DOF) + 板轴方向 (1 DOF):
  - >=2 对可见: 用质心做 2D Kabsch, 长基线 -> yaw 很准
  - 只 1 对可见: 质心给 2 DOF, 板轴给 yaw, 但 yaw 按 间距/噪声 诚实给大 sigma
"""
import io
import json
import math
import os

import numpy as np

_TWO_PI = 2.0 * math.pi


# ---------------------------------------------------------------- 角度工具
def wrap_pi(a):
    a = math.fmod(a + math.pi, _TWO_PI)
    if a < 0.0:
        a += _TWO_PI
    return a - math.pi


def canonical_axis(dx, dy):
    """把板轴当成无向直线, 归一到 (-pi/2, pi/2]。

    两块板谁在左谁在右本身没有语义 (取决于扫描顺序), 所以轴方向有 180° 歧义;
    归一到半圆后, 已知/检测两侧都能比较。
    """
    yaw = math.atan2(dy, dx)
    if yaw > math.pi * 0.5:
        yaw -= math.pi
    elif yaw <= -math.pi * 0.5:
        yaw += math.pi
    return yaw


def circular_mean(angles):
    s = sum(math.sin(a) for a in angles)
    c = sum(math.cos(a) for a in angles)
    if abs(s) < 1e-12 and abs(c) < 1e-12:
        return 0.0
    return math.atan2(s, c)


# ---------------------------------------------------------------- 2D 激光
def scan_to_xyz(ranges, intensities, angle_min, angle_increment,
                intensity_min=0.0, min_range=0.0, max_range=30.0):
    """2D LaserScan 极坐标 -> laser 系 3D 点 (z=0) + 有效强度。

    无效/超量程/低强度点先过滤；intensity_min>0 时缺少强度通道直接判无目标。
    返回 ``(xyz (M,3), intensity (M,))``，无有效点返回空数组。
    """
    empty_xyz = np.empty((0, 3), dtype=np.float64)
    empty_it = np.empty((0,), dtype=np.float64)
    r = np.asarray(ranges, dtype=np.float64).ravel()
    n = int(r.shape[0])
    if n == 0:
        return empty_xyz, empty_it
    has_it = False
    if intensities is None:
        it = np.zeros(n, dtype=np.float64)
    else:
        it = np.asarray(intensities, dtype=np.float64).ravel()
        has_it = (it.shape[0] == n)
        if not has_it:
            if intensity_min > 0.0:
                return empty_xyz, empty_it
            it = np.zeros(n, dtype=np.float64)
    valid = np.isfinite(r) & (r >= float(min_range)) & (r <= float(max_range))
    if intensity_min > 0.0:
        if not has_it:
            return empty_xyz, empty_it
        valid &= np.isfinite(it) & (it >= float(intensity_min))
    idx = np.nonzero(valid)[0]
    if idx.size == 0:
        return empty_xyz, empty_it
    ang = float(angle_min) + idx.astype(np.float64) * float(angle_increment)
    rr = r[idx]
    xyz = np.column_stack((rr * np.cos(ang), rr * np.sin(ang),
                           np.zeros(idx.size, dtype=np.float64)))
    return xyz, it[idx]


# ---------------------------------------------------------------- 聚类
def cluster_centroids(xyz, intensity, intensity_min=100.0, min_range=0.3,
                      link_dist=0.20, min_pts=3, max_pts=300,
                      max_extent=None):
    """强度阈值 + 3D 网格邻接聚类 -> [(x, y, z, n_pts)]。

    xyz: (N,3) 点; intensity: (N,) 强度。与核心 detector 同一套几何参数,
    但独立实现, 保证插件不会因为核心重构而失效。
    """
    pts = np.asarray(xyz, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] < 3 or pts.shape[0] == 0:
        return []
    it = np.asarray(intensity, dtype=np.float64).ravel()
    if it.shape[0] != pts.shape[0]:
        it = np.resize(it, pts.shape[0])
    r2 = pts[:, 0] ** 2 + pts[:, 1] ** 2 + pts[:, 2] ** 2
    m = np.isfinite(pts).all(axis=1) & (it >= intensity_min)
    if min_range > 0.0:
        # 非有限点先换成 -1 再比较: 既排除它们, 又不让 NaN 触发 invalid-value 警告。
        # (不能用 nan_to_num(nan=...): 老 numpy / python2 不支持该关键字)
        m &= np.where(np.isfinite(r2), r2, -1.0) >= min_range * min_range
    sel = pts[m]
    n = int(sel.shape[0])
    if n < min_pts:
        return []

    link = float(link_dist)
    keys = np.floor(sel / link).astype(np.int64)
    cells = {}
    for i in range(n):
        k = (int(keys[i, 0]), int(keys[i, 1]), int(keys[i, 2]))
        cells.setdefault(k, []).append(i)

    parent = list(range(n))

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

    # 同格内的点也必须互连: 格边长 = link_dist, 同格最远可达 link*sqrt(3),
    # 所以不能"同格即同簇", 要按距离判。漏了这一步, 整簇落在一个格里就会被拆成
    # 单点、再被 min_pts 全部滤掉 (核心的 numpy 快路径现在就是这个行为)。
    for ids in cells.values():
        for a in range(len(ids)):
            pa = sel[ids[a]]
            for b in range(a + 1, len(ids)):
                pb = sel[ids[b]]
                ddx = pa[0] - pb[0]
                ddy = pa[1] - pb[1]
                ddz = pa[2] - pb[2]
                if ddx * ddx + ddy * ddy + ddz * ddz <= l2:
                    union(ids[a], ids[b])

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
                        pi = sel[i]
                        for j in other:
                            pj = sel[j]
                            ddx = pi[0] - pj[0]
                            ddy = pi[1] - pj[1]
                            ddz = pi[2] - pj[2]
                            if ddx * ddx + ddy * ddy + ddz * ddz <= l2:
                                union(i, j)
    groups = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(i)

    out = []
    for ids in groups.values():
        if len(ids) < min_pts or len(ids) > max_pts:
            continue
        pts = sel[ids]
        if max_extent is not None and float(max_extent) > 0.0:
            # 2D 反光贴在激光正对墙面/护栏时，镜面反射会连成很宽的簇；
            # 真正的反光板是窄的紧凑簇。用簇的包围盒对角线筛掉宽簇。
            ext = float(np.linalg.norm(pts.max(axis=0) - pts.min(axis=0)))
            if ext > float(max_extent):
                continue
        c = pts.mean(axis=0)
        out.append((float(c[0]), float(c[1]), float(c[2]), len(ids)))
    return out


# ---------------------------------------------------------------- 成对识别
class PairDetector(object):
    """按中心间距把簇组成已知的板对; 间距 = 身份, 不需要位姿。"""

    def __init__(self, codes, tol=0.035, dz_max=0.15, max_range=12.0):
        # codes: [(code_m, name)]
        self.codes = [(float(c), str(n)) for (c, n) in codes]
        self.tol = float(tol)
        self.dz_max = float(dz_max)
        self.max_range = float(max_range)

    def detect(self, clusters):
        """clusters: [(x,y,z[,n])] (lidar 系)。

        返回 [dict(name, code, sep, sep_err, center, axis, members)], 每个簇最多
        用一次 (按间距误差从小到大贪心占用)。
        """
        if not self.codes or len(clusters) < 2:
            return []
        cands = []
        n = len(clusters)
        rmax2 = self.max_range * self.max_range
        for i in range(n):
            ci = clusters[i]
            if ci[0] * ci[0] + ci[1] * ci[1] > rmax2:
                continue
            for j in range(i + 1, n):
                cj = clusters[j]
                if cj[0] * cj[0] + cj[1] * cj[1] > rmax2:
                    continue
                if abs(cj[2] - ci[2]) > self.dz_max:
                    continue
                dx = cj[0] - ci[0]
                dy = cj[1] - ci[1]
                sep = math.hypot(dx, dy)
                if sep <= 1e-6:
                    continue
                best = None
                for (code, name) in self.codes:
                    e = abs(sep - code)
                    if e <= self.tol and (best is None or e < best[0]):
                        best = (e, code, name)
                if best is None:
                    continue
                cands.append((best[0], i, j, best[1], best[2], sep, dx / sep, dy / sep))
        cands.sort()
        used = set()
        out = []
        for (e, i, j, code, name, sep, ax, ay) in cands:
            if i in used or j in used:
                continue
            used.add(i)
            used.add(j)
            ci, cj = clusters[i], clusters[j]
            out.append(dict(
                name=name, code=code, sep=sep, sep_err=e,
                center=((ci[0] + cj[0]) * 0.5, (ci[1] + cj[1]) * 0.5,
                        (ci[2] + cj[2]) * 0.5),
                axis=(ax, ay, 0.0),
                members=(i, j),
            ))
        return out


# ---------------------------------------------------------------- 坐标搬运
def rotate(R, v):
    """R: 3x3 (nested list / ndarray), v: 3 -> tuple"""
    x, y, z = float(v[0]), float(v[1]), float(v[2])
    return (R[0][0] * x + R[0][1] * y + R[0][2] * z,
            R[1][0] * x + R[1][1] * y + R[1][2] * z,
            R[2][0] * x + R[2][1] * y + R[2][2] * z)


def pair_to_body(pair, R_lb, t_lb):
    """lidar 系板对 -> base_footprint 系。

    yaw 是板轴在 body 系的方向, 已归一到 (-pi/2, pi/2]。
    """
    c = rotate(R_lb, pair['center'])
    b = (c[0] + t_lb[0], c[1] + t_lb[1], c[2] + t_lb[2])
    a = rotate(R_lb, pair['axis'])
    yaw = canonical_axis(a[0], a[1])
    return dict(name=pair['name'], code=pair['code'], sep=pair['sep'],
                sep_err=pair['sep_err'], x=b[0], y=b[1], z=b[2], yaw=yaw)


def make_observation(pair_body, stamp, session='', sigma_xy=0.05,
                     source=None):
    """body 系板对 -> 观测账本一行 (JSON 可序列化)。

    注意: 这里 **没有 map 坐标**。坐标是后处理用优化后的位姿算出来的派生量,
    所以后端重优化后只要再跑一遍后处理, 贴纸坐标自动跟着变。
    """
    sep = max(float(pair_body['sep']), 0.05)
    sig_yaw = math.atan2(sigma_xy, sep)
    obs = dict(
        t=round(float(stamp), 6), session=str(session),
        type='reflector_pair', key=str(pair_body['name']),
        x=round(float(pair_body['x']), 4),
        y=round(float(pair_body['y']), 4),
        z=round(float(pair_body['z']), 4),
        yaw=round(float(pair_body['yaw']), 6),
        sep=round(float(pair_body['sep']), 4),
        sep_err=round(float(pair_body['sep_err']), 4),
        sigma_xy=float(sigma_xy), sigma_yaw=round(sig_yaw, 6),
        meta=dict(code=float(pair_body['code'])),
    )
    if source is not None:
        obs['source'] = str(source)
    return obs


# ---------------------------------------------------------------- 账本 IO
def append_jsonl(path, obj):
    if not path:
        return
    d = os.path.dirname(os.path.abspath(os.path.expanduser(path)))
    if d and not os.path.isdir(d):
        try:
            os.makedirs(d)
        except OSError:
            pass
    with io.open(os.path.expanduser(path), 'a', encoding='utf-8') as f:
        f.write(json.dumps(obj, ensure_ascii=False, sort_keys=True) + u'\n')
        f.flush()


def read_jsonl(path):
    out = []
    with io.open(os.path.expanduser(path), 'r', encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if line:
                out.append(json.loads(line))
    return out


class ObservationLog(object):
    """追加写观测账本; 常开句柄, 按周期 flush (建图时被 kill 也不丢太多)。"""

    def __init__(self, path, flush_period=1.0):
        self.path = os.path.expanduser(path) if path else u''
        self.flush_period = float(flush_period)
        self._f = None
        self._last_flush = 0.0
        self.count = 0
        if self.path:
            d = os.path.dirname(os.path.abspath(self.path))
            if d and not os.path.isdir(d):
                try:
                    os.makedirs(d)
                except OSError:
                    pass
            self._f = io.open(self.path, 'a', encoding='utf-8')

    def enabled(self):
        return self._f is not None

    def write(self, obj, now=None):
        if self._f is None:
            return False
        self._f.write(json.dumps(obj, ensure_ascii=False, sort_keys=True) + u'\n')
        self.count += 1
        t = float(now) if now is not None else 0.0
        if t - self._last_flush >= self.flush_period:
            self._f.flush()
            self._last_flush = t
        return True

    def close(self):
        if self._f is not None:
            try:
                self._f.flush()
                self._f.close()
            except Exception:
                pass
            self._f = None


# ---------------------------------------------------------------- 配准
def solve_2d(k, d):
    """2D 刚体: 把 d 对齐到 k, 返回 (yaw, tx, ty, rms)。"""
    n = float(len(k))
    kx = sum(p[0] for p in k) / n
    ky = sum(p[1] for p in k) / n
    dx = sum(p[0] for p in d) / n
    dy = sum(p[1] for p in d) / n
    s1 = s2 = 0.0
    for (ka, kb), (da, db) in zip(k, d):
        ka -= kx
        kb -= ky
        da -= dx
        db -= dy
        s1 += da * ka + db * kb
        s2 += da * kb - db * ka     # (d x k): 旋转 d -> k
    yaw = math.atan2(s2, s1)
    c, s = math.cos(yaw), math.sin(yaw)
    tx = kx - (c * dx - s * dy)
    ty = ky - (s * dx + c * dy)
    res = 0.0
    for (ka, kb), (da, db) in zip(k, d):
        ex = c * da - s * db + tx - ka
        ey = s * da + c * db + ty - kb
        res += ex * ex + ey * ey
    return yaw, tx, ty, math.sqrt(res / max(1.0, n))


class PairMatcher(object):
    """已知板对 (map 系) + 检测板对 (body 系) + 当前位姿 -> 绝对位姿修正。

    与旧的盲配准不同: 身份由间距编码唯一确定, 不枚举组合, 也就不会有
    "2 点恒零残差 -> 撞到远处同几何板对" 的问题。
    """

    def __init__(self, known, max_range=20.0, max_correction=10.0,
                 max_correction_deg=20.0, sigma_xy=0.05, sigma_yaw_min=0.02):
        # known: [dict(name, x, y, yaw)]
        self.known = {}
        for k in known:
            self.known[str(k['name'])] = (float(k['x']), float(k['y']),
                                          canonical_axis(math.cos(float(k.get('yaw', 0.0))),
                                                         math.sin(float(k.get('yaw', 0.0)))))
        self.max_range = float(max_range)
        self.max_correction = float(max_correction)
        self.yaw_lim = math.radians(float(max_correction_deg))
        self.sigma_xy = float(sigma_xy)
        self.sigma_yaw_min = float(sigma_yaw_min)

    def match(self, pairs_body, pose):
        """pose: (x, y, yaw) 当前位姿 (map 系)。

        返回 None 或不含 None 的 dict:
          x, y, yaw     修正后的绝对位姿
          n_pairs, rms, bearing, sigma_xy, sigma_yaw, names, seps
        """
        if not self.known or not pairs_body:
            return None
        px, py, pyaw = float(pose[0]), float(pose[1]), float(pose[2])
        c, s = math.cos(pyaw), math.sin(pyaw)
        known_pts, det_pts = [], []
        axis_fixes = []
        seps = []
        sep_errs = []
        names = []
        for pb in pairs_body:
            k = self.known.get(str(pb['name']))
            if k is None:
                continue
            mx = c * pb['x'] - s * pb['y'] + px
            my = s * pb['x'] + c * pb['y'] + py
            if math.hypot(k[0] - mx, k[1] - my) > self.max_range:
                continue
            known_pts.append((k[0], k[1]))
            det_pts.append((mx, my))
            obs_yaw = pyaw + pb['yaw']
            axis_fixes.append(wrap_pi(k[2] - canonical_axis(math.cos(obs_yaw),
                                                            math.sin(obs_yaw))))
            seps.append(float(pb['sep']))
            sep_errs.append(float(pb['sep_err']))
            names.append(str(pb['name']))
        n = len(known_pts)
        if n == 0:
            return None

        if n >= 2:
            yaw_c, rx, ry, rms = solve_2d(known_pts, det_pts)
            sig_yaw = self.sigma_yaw_min / math.sqrt(n)
        else:
            # 只有一对: 质心给 2 DOF, 板轴给 yaw; 板轴噪声 = sigma_xy / sep
            yaw_c = axis_fixes[0]
            cc, ss = math.cos(yaw_c), math.sin(yaw_c)
            rx = known_pts[0][0] - (cc * det_pts[0][0] - ss * det_pts[0][1])
            ry = known_pts[0][1] - (ss * det_pts[0][0] + cc * det_pts[0][1])
            rms = sep_errs[0]
            sig_yaw = max(self.sigma_yaw_min,
                          math.atan2(self.sigma_xy, max(seps[0], 0.05)))

        if abs(yaw_c) > self.yaw_lim:
            return None
        cc, ss = math.cos(yaw_c), math.sin(yaw_c)
        est_x = cc * px - ss * py + rx
        est_y = ss * px + cc * py + ry
        if math.hypot(est_x - px, est_y - py) > self.max_correction:
            return None

        kx = sum(p[0] for p in known_pts) / float(n)
        ky = sum(p[1] for p in known_pts) / float(n)
        bearing = 0.0
        if math.hypot(kx - est_x, ky - est_y) > 1e-3:
            bearing = math.atan2(ky - est_y, kx - est_x)

        return dict(x=est_x, y=est_y, yaw=pyaw + yaw_c,
                    n_pairs=n, rms=rms, bearing=bearing,
                    sigma_xy=self.sigma_xy / math.sqrt(n),
                    sigma_yaw=max(self.sigma_yaw_min, sig_yaw),
                    names=names, seps=seps)


class BoardMatcher(object):
    """单块/多块反光贴按地图位置关联 -> 绝对位姿修正 (不依赖板对间距编码)。

    现场新贴的反光贴可能只有单块能看清/间距编码不稳; 这里直接把 2D 高强
    窄簇质心投到 map 系, 在 ``assoc_gate`` 内就近关联到已知反光贴地图点,
    再按 2D 刚体 (>=2 块) 或平移 (1 块) 修正当前位姿. 每块地标至多匹配一次。
    """

    def __init__(self, known, assoc_gate=3.0, max_correction=3.0,
                 max_correction_deg=10.0, sigma_xy=0.08, sigma_yaw_min=0.02):
        self.known = []
        for k in known:
            self.known.append((str(k['name']), float(k['x']), float(k['y'])))
        self.assoc_gate = float(assoc_gate)
        self.max_correction = float(max_correction)
        self.yaw_lim = math.radians(float(max_correction_deg))
        self.sigma_xy = float(sigma_xy)
        self.sigma_yaw_min = float(sigma_yaw_min)

    def match(self, boards_body, pose):
        """boards_body: [dict(x,y,...)] body 系板质心; pose: (x,y,yaw) map 系。

        返回 None 或 dict(x, y, yaw, n_boards, n_pairs, rms, bearing,
        sigma_xy, sigma_yaw, names)。
        """
        if not self.known or not boards_body:
            return None
        px, py, pyaw = float(pose[0]), float(pose[1]), float(pose[2])
        c, s = math.cos(pyaw), math.sin(pyaw)
        cands = []
        for bi, b in enumerate(boards_body):
            bx, by = float(b['x']), float(b['y'])
            mx = c * bx - s * by + px
            my = s * bx + c * by + py
            for li, (name, kx, ky) in enumerate(self.known):
                d = math.hypot(kx - mx, ky - my)
                if d <= self.assoc_gate:
                    cands.append((d, bi, li, mx, my))
        if not cands:
            return None
        cands.sort()
        used_b = set()
        used_l = set()
        known_pts, det_pts, names = [], [], []
        for d, bi, li, mx, my in cands:
            if bi in used_b or li in used_l:
                continue
            used_b.add(bi)
            used_l.add(li)
            name, kx, ky = self.known[li]
            known_pts.append((kx, ky))
            det_pts.append((mx, my))
            names.append(name)
        n = len(known_pts)
        if n == 0:
            return None
        if n >= 2:
            yaw_c, rx, ry, rms = solve_2d(known_pts, det_pts)
            sig_yaw = self.sigma_yaw_min / math.sqrt(n)
        else:
            yaw_c = 0.0
            rx = known_pts[0][0] - det_pts[0][0]
            ry = known_pts[0][1] - det_pts[0][1]
            rms = math.hypot(rx, ry)
            sig_yaw = math.pi * 0.5   # 单块不给航向信息
        if abs(yaw_c) > self.yaw_lim:
            return None
        cc, ss = math.cos(yaw_c), math.sin(yaw_c)
        est_x = cc * px - ss * py + rx
        est_y = ss * px + cc * py + ry
        if math.hypot(est_x - px, est_y - py) > self.max_correction:
            return None
        kx = sum(p[0] for p in known_pts) / float(n)
        ky = sum(p[1] for p in known_pts) / float(n)
        bearing = 0.0
        if math.hypot(kx - est_x, ky - est_y) > 1e-3:
            bearing = math.atan2(ky - est_y, kx - est_x)
        return dict(x=est_x, y=est_y, yaw=pyaw + yaw_c,
                    n_boards=n, n_pairs=n, rms=rms, bearing=bearing,
                    sigma_xy=self.sigma_xy / math.sqrt(n),
                    sigma_yaw=max(self.sigma_yaw_min, sig_yaw),
                    names=names)
