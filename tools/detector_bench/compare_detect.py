# -*- coding: utf-8 -*-
"""用录包对比反光板检测器: 修复前(只并相邻格) vs 修复后(同格内也按距离并) vs O(n^2) 参考。

    python tools/detector_bench/compare_detect.py <bag> [--frames 300] [--intensity 150]

只读点云, 不需要 ROS: 反光板节点的 detect() 通过测试桩加载 (走真实代码路径)。
"""
from __future__ import print_function

import argparse
import math
import os
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'ros1_ws', 'src', 'rosiwit_slam_ros1', 'test'))

import lz4.frame
import numpy as np

from test_reflector_absolute_node import load_node_with_stubs

CLOUD_TOPIC = '/vanjee_points722'


# ------------------------------------------------------------------ bag 读取
def read_header(buf, i):
    n = struct.unpack_from('<I', buf, i)[0]
    i += 4
    h = {}
    end = i + n
    while i < end:
        ln = struct.unpack_from('<I', buf, i)[0]
        i += 4
        f = buf[i:i + ln]
        i += ln
        k, _, v = f.partition(b'=')
        h[k.decode()] = v
    return h, end


def cloud_msgs(path, topic=CLOUD_TOPIC, limit=10 ** 9):
    """按时间顺序产出 (stamp, height, width, point_step, fields, data)。"""
    conns = {}
    sent = 0
    with open(path, 'rb') as f:
        f.readline()
        while sent < limit:
            lb = f.read(4)
            if len(lb) < 4:
                break
            h, i = read_header(lb + f.read(struct.unpack('<I', lb)[0]), 0)
            dl = struct.unpack('<I', f.read(4))[0]
            data = f.read(dl)
            op = h.get('op', b'\0')[0]
            if op == 7:
                if 'conn' in h:
                    conns[struct.unpack('<I', h['conn'])[0]] = h.get('topic', b'').decode()
                continue
            if op != 5:
                continue
            buf = lz4.frame.decompress(data) if h.get('compression', b'none') == b'lz4' else data
            i = 0
            while i + 4 <= len(buf):
                hh, i = read_header(buf, i)
                if i + 4 > len(buf):
                    break
                ld = struct.unpack_from('<I', buf, i)[0]
                i += 4
                if i + ld > len(buf):
                    break
                d = buf[i:i + ld]
                i += ld
                o = hh.get('op', b'\0')[0]
                if o == 7 and 'conn' in hh:
                    conns[struct.unpack('<I', hh['conn'])[0]] = hh.get('topic', b'').decode()
                    continue
                if o != 2:
                    continue
                if conns.get(struct.unpack('<I', hh['conn'])[0], '') != topic:
                    continue
                rec = parse_cloud(d)
                if rec is not None:
                    sent += 1
                    yield rec
                    if sent >= limit:
                        return


def parse_cloud(d):
    try:
        off = 12
        ln = struct.unpack_from('<I', d, off)[0]
        off += 4 + ln
        h, w = struct.unpack_from('<II', d, off)
        off += 8
        sec, nsec = struct.unpack_from('<II', d, 4)
        nf = struct.unpack_from('<I', d, off)[0]
        off += 4
        fields = []
        for _ in range(nf):
            nl = struct.unpack_from('<I', d, off)[0]
            off += 4
            name = d[off:off + nl].decode()
            off += nl
            fo = struct.unpack_from('<I', d, off)[0]
            off += 9
            fields.append((name, fo))
        off += 1
        ps, rs = struct.unpack_from('<II', d, off)
        off += 8
        dl = struct.unpack_from('<I', d, off)[0]
        off += 4
        return (sec + nsec * 1e-9, h, w, ps, fields, d[off:off + dl])
    except Exception:
        return None


# ------------------------------------------------------------------ 消息桩
class _Field(object):
    def __init__(self, name, offset):
        self.name, self.offset = name, offset


class _Cloud(object):
    def __init__(self, rec):
        self._t, self.height, self.width, self.point_step, fields, self.data = rec
        self.fields = [_Field(n, o) for (n, o) in fields]


# ------------------------------------------------------------------ 修复前的算法
def detect_old(node, msg):
    """2026-12-09 修复前的 numpy 快路径: 只并相邻格, 同格内的点从不相连。"""
    fields = dict((f.name, f) for f in msg.fields)
    for k in ('x', 'y', 'z', 'intensity'):
        if k not in fields:
            return []
    step = int(msg.point_step)
    n = int(msg.width) * int(msg.height)
    if step <= 0 or n <= 0:
        return []
    dt = np.dtype({'names': ['x', 'y', 'z', 'i'],
                   'formats': ['<f4'] * 4,
                   'offsets': [fields['x'].offset, fields['y'].offset,
                               fields['z'].offset, fields['intensity'].offset],
                   'itemsize': step})
    arr = np.frombuffer(msg.data, dtype=dt, count=min(n, len(msg.data) // step))
    x = arr['x'].astype(np.float64)
    y = arr['y'].astype(np.float64)
    z = arr['z'].astype(np.float64)
    it = arr['i'].astype(np.float64)
    r2 = x * x + y * y + z * z
    m = np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & (it >= node.intensity_min)
    if node.min_range > 0:
        m &= r2 >= node.min_range * node.min_range
    pts = np.column_stack((x[m], y[m], z[m]))
    nn = pts.shape[0]
    if nn < node.min_pts:
        return []
    link = node.link_dist
    keys = np.floor(pts / link).astype(np.int64)
    cells = {}
    for i in range(nn):
        cells.setdefault((keys[i, 0], keys[i, 1], keys[i, 2]), []).append(i)
    parent = list(range(nn))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    l2 = link * link
    for (kx, ky, kz), ids in cells.items():
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    other = cells.get((kx + dx, ky + dy, kz + dz))
                    if not other or other is ids:
                        continue
                    if (dx, dy, dz) <= (0, 0, 0):
                        continue
                    for i in ids:
                        for j in other:
                            ddx = pts[i, 0] - pts[j, 0]
                            ddy = pts[i, 1] - pts[j, 1]
                            ddz = pts[i, 2] - pts[j, 2]
                            if ddx * ddx + ddy * ddy + ddz * ddz <= l2:
                                ri, rj = find(i), find(j)
                                if ri != rj:
                                    parent[ri] = rj
    groups = {}
    for i in range(nn):
        groups.setdefault(find(i), []).append(i)
    out = []
    for ids in groups.values():
        if len(ids) < node.min_pts or len(ids) > node.max_pts:
            continue
        out.append(tuple(pts[ids].mean(axis=0)))
    return out


def filtered_points(node, msg):
    fields = dict((f.name, f) for f in msg.fields)
    step = int(msg.point_step)
    n = int(msg.width) * int(msg.height)
    dt = np.dtype({'names': ['x', 'y', 'z', 'i'],
                   'formats': ['<f4'] * 4,
                   'offsets': [fields['x'].offset, fields['y'].offset,
                               fields['z'].offset, fields['intensity'].offset],
                   'itemsize': step})
    arr = np.frombuffer(msg.data, dtype=dt, count=min(n, len(msg.data) // step))
    it = arr['i'].astype(np.float64)
    return int((np.isfinite(arr['x']) & (it >= node.intensity_min)).sum())


def match_err(a, b):
    """最近邻距离: 两组质心的一致程度 (修复前后应该只在簇划分上有差别)。"""
    if not a or not b:
        return float('nan')
    tot = 0.0
    for p in a:
        tot += min(math.hypot(p[0] - q[0], p[1] - q[1]) for q in b)
    return tot / len(a)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--frames', type=int, default=300)
    ap.add_argument('--intensity', type=float, default=150.0)
    ap.add_argument('--ref-frames', type=int, default=10)
    ap.add_argument('--link', type=float, default=0.20)
    args = ap.parse_args()

    mod, fake = load_node_with_stubs()
    fake.params = {'intensity_min': args.intensity, 'cluster_link_dist': args.link,
                   'cluster_min_pts': 3, 'cluster_max_pts': 300, 'min_range': 0.3}
    node = mod.ReflectorNode()

    n = 0
    t_new = t_old = 0.0
    c_new = c_old = 0
    lost = 0
    diff = 0
    pts_sum = 0
    ref_err = []
    worst = []
    for rec in cloud_msgs(args.bag, limit=args.frames):
        msg = _Cloud(rec)
        n += 1
        pts_sum += filtered_points(node, msg)

        t0 = time.time()
        a = node.detect(msg)
        t_new += time.time() - t0
        t0 = time.time()
        b = detect_old(node, msg)
        t_old += time.time() - t0
        c_new += len(a)
        c_old += len(b)
        if not b and a:
            lost += 1
        if len(a) != len(b):
            diff += 1

        if len(ref_err) < args.ref_frames:
            msg._points = _points_of(msg)
            ref = node._detect_py(msg)
            ref_err.append(match_err(a, ref))

        if not b and a and len(worst) < 5:
            worst.append((msg._t, len(a), a[:3]))

    if n == 0:
        print('no cloud frames parsed')
        return
    print('bag            : %s' % args.bag)
    print('frames         : %d  (intensity>=%.0f, link=%.2f)' % (n, args.intensity, args.link))
    print('filtered points: %d total, %.0f/frame' % (pts_sum, float(pts_sum) / n))
    print('clusters  new  : %d  (%.2f/frame)' % (c_new, float(c_new) / n))
    print('clusters  old  : %d  (%.2f/frame)' % (c_old, float(c_old) / n))
    print('frames old=0 new>0 : %d  (%.1f%%)' % (lost, 100.0 * lost / n))
    print('frames count differs: %d  (%.1f%%)' % (diff, 100.0 * diff / n))
    print('time/frame  new: %.2f ms   old: %.2f ms' % (1000 * t_new / n, 1000 * t_old / n))
    if ref_err:
        good = [e for e in ref_err if e == e]
        if good:
            print('new vs O(n^2) ref dist: mean %.4f m over %d frames' %
                  (sum(good) / len(good), len(good)))
    for (t, k, c) in worst:
        print('  lost frame t=%.2f: new found %d %s' % (t, k, c))


def _points_of(msg):
    fields = dict((f.name, f) for f in msg.fields)
    step = int(msg.point_step)
    n = int(msg.width) * int(msg.height)
    dt = np.dtype({'names': ['x', 'y', 'z', 'i'],
                   'formats': ['<f4'] * 4,
                   'offsets': [fields['x'].offset, fields['y'].offset,
                               fields['z'].offset, fields['intensity'].offset],
                   'itemsize': step})
    arr = np.frombuffer(msg.data, dtype=dt, count=min(n, len(msg.data) // step))
    return list(zip(arr['x'].tolist(), arr['y'].tolist(), arr['z'].tolist(),
                    arr['i'].tolist()))


if __name__ == '__main__':
    main()
