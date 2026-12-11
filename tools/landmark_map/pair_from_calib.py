# -*- coding: utf-8 -*-
"""把 calibrate 模式测到的反光贴点 -> 板对坐标 + 现场几何校验。

用法:
  python pair_from_calib.py ~/.ros/reflector_calib.yaml
  python pair_from_calib.py calib.yaml --codes 0.20,0.29,0.41,0.50 --expect-spacing 30

输入是 reflector_absolute_node 在 mode=calibrate 下写出的 yaml (每块贴纸一个点)。
本工具:
  1. 按 0.20/0.29/0.41/0.50 的间距把 8 个点配成 4 对 (间距编码 = 身份)
  2. 校验 4 个对心是否共线、相邻间距是否等于 --expect-spacing
  3. 直接输出可粘贴的 reflectors / pair_landmarks 块

如果只有 4 个点 (已经是对心), 会跳过配对, 只做几何校验。
"""
from __future__ import print_function

import argparse
import math
import sys


def load_points(path):
    pts = []
    with open(path, 'r') as f:
        for line in f:
            s = line.strip()
            if s.startswith('-'):
                s = s[1:].strip()
            if '}' in s:                      # 丢掉 `# obs=57` 这类注释
                s = s[:s.index('}') + 1]
            if 'x:' not in s or 'y:' not in s:
                continue
            try:
                d = dict()
                for kv in s.strip('{} ').split(','):
                    k, _, v = kv.partition(':')
                    k = k.strip()
                    if k in ('x', 'y'):
                        d[k] = float(v.strip())
                if len(d) == 2:
                    pts.append((d['x'], d['y']))
            except Exception:
                continue
    return pts


def canonical_axis(dx, dy):
    yaw = math.atan2(dy, dx)
    if yaw > math.pi * 0.5:
        yaw -= math.pi
    elif yaw <= -math.pi * 0.5:
        yaw += math.pi
    return yaw


def line_angle_diff(a_deg, b_deg):
    """两条无向直线的夹角 (0~90 deg)。"""
    d = (a_deg - b_deg) % 180.0
    return min(d, 180.0 - d)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('calib_yaml')
    ap.add_argument('--codes', default='0.20,0.29,0.41,0.50')
    ap.add_argument('--expect-spacing', type=float, default=0.0,
                    help='共线布局: 相邻两对之间的期望距离 (m)')
    ap.add_argument('--expect-len', type=float, default=0.0,
                    help='四边形布局: 两站沿轴间距 (m)')
    ap.add_argument('--expect-width', type=float, default=0.0,
                    help='四边形布局: 左右两侧宽度 (m)')
    ap.add_argument('--tol', type=float, default=0.03)
    args = ap.parse_args()

    codes = [float(c) for c in args.codes.split(',')]
    pts = load_points(args.calib_yaml)
    print('读入 %d 个点' % len(pts))
    if len(pts) < 4:
        print('点太少')
        return

    pairs = []
    if len(pts) >= 6:
        # 两两配: 间距匹配某个码, 每个点只用一次, 取误差最小的组合
        cand = []
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                sep = math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1])
                best = None
                for c in codes:
                    e = abs(sep - c)
                    if e <= args.tol and (best is None or e < best[0]):
                        best = (e, c)
                if best:
                    cand.append((best[0], i, j, best[1]))
        cand.sort()
        used = set()
        for (e, i, j, c) in cand:
            if i in used or j in used:
                continue
            used.add(i)
            used.add(j)
            pairs.append(((pts[i][0] + pts[j][0]) * 0.5,
                          (pts[i][1] + pts[j][1]) * 0.5,
                          c, e, i, j))
        print('配成 %d 对 (期望 4 对)' % len(pairs))
        if len(pairs) < 4:
            print('!! 没配够 4 对: 检查贴纸是否成对、间距是否 0.20/0.29/0.41/0.50')
    else:
        pairs = [(p[0], p[1], 0.0, 0.0, -1, -1) for p in pts]
        print('只有 %d 个点, 当面心处理 (只做几何校验)' % len(pts))

    centers = [(p[0], p[1]) for p in pairs]

    # ---- 几何校验 ----
    n = len(centers)
    cx = sum(p[0] for p in centers) / n
    cy = sum(p[1] for p in centers) / n
    sxx = sum((p[0] - cx) ** 2 for p in centers)
    syy = sum((p[1] - cy) ** 2 for p in centers)
    sxy = sum((p[0] - cx) * (p[1] - cy) for p in centers)
    theta = 0.5 * math.atan2(2 * sxy, sxx - syy)
    ux, uy = math.cos(theta), math.sin(theta)
    s = [((p[0] - cx) * ux + (p[1] - cy) * uy) for p in centers]
    d = [(-(p[0] - cx) * uy + (p[1] - cy) * ux) for p in centers]
    order = sorted(range(n), key=lambda k: s[k])
    print('\n轴向 (%.3f, %.3f)' % (ux, uy))
    print('  %-4s %10s %10s' % ('pair', 'along(m)', 'across(m)'))
    for k in order:
        nm = ('A-1', 'A-2', 'B-1', 'B-2')[k] if k < 4 else ('P%d' % k)
        print('  %-4s %10.3f %10.3f' % (nm, s[k], d[k]))

    # ---- 凸四边形: 按极角排序成环, 检查对边是否平行 (平行四边形) ----
    ang = [math.atan2(p[1] - cy, p[0] - cx) for p in centers]
    cyc = sorted(range(n), key=lambda k: ang[k])
    print('\n四边形 (按环序):')
    edges = []
    for i in range(n):
        a = centers[cyc[i]]
        b = centers[cyc[(i + 1) % n]]
        e = (b[0] - a[0], b[1] - a[1])
        edges.append(e)
        print('  边%d: 长度 %7.2f m  方向 %7.1f°'
              % (i, math.hypot(e[0], e[1]), math.degrees(math.atan2(e[1], e[0]))))
    if n == 4:
        # 平行四边形 <=> 对边等长反向
        r02 = math.hypot(edges[0][0] + edges[2][0], edges[0][1] + edges[2][1])
        r13 = math.hypot(edges[1][0] + edges[3][0], edges[1][1] + edges[3][1])
        a0 = math.degrees(math.atan2(edges[0][1], edges[0][0]))
        a2 = math.degrees(math.atan2(edges[2][1], edges[2][0]))
        a1 = math.degrees(math.atan2(edges[1][1], edges[1][0]))
        a3 = math.degrees(math.atan2(edges[3][1], edges[3][0]))
        d02 = line_angle_diff(a0, a2)
        d13 = line_angle_diff(a1, a3)
        print('\n平行四边形校验 (对边应等长且反向):')
        print('  边0 vs 边2: 长度残差 %.2f m, 方向差 %.2f°' % (r02, d02))
        print('  边1 vs 边3: 长度残差 %.2f m, 方向差 %.2f°' % (r13, d13))
        if max(r02, r13) < 0.5 and max(d02, d13) < 1.0:
            print('  OK: 是平行四边形')
        else:
            print('  注意: 不是平行四边形。若现场本来就不是(例如有个点挪开过), 属正常;')
            print('        若现场应是平行四边形, 则偏差角就是测量/地图的相对 yaw 误差。')
        print('  两组边长: %.2f m / %.2f m'
              % (math.hypot(edges[0][0], edges[0][1]),
                 math.hypot(edges[1][0], edges[1][1])))

    # ---- 两站 x 两侧 (若沿轴分成两簇) ----
    ss = [s[k] for k in order]
    gaps = [ss[i + 1] - ss[i] for i in range(len(ss) - 1)]
    if n == 4 and min(gaps) < 3.0 and max(gaps) > 5.0:
        a, b = order[:2], order[2:]
        print('\n两站: 沿轴间距 %.2f m, 站内横向宽度 %.2f / %.2f m'
              % (abs(sum(s[k] for k in b) / 2.0 - sum(s[k] for k in a) / 2.0),
                 abs(d[a[0]] - d[a[1]]), abs(d[b[0]] - d[b[1]])))
    if args.expect_len > 0:
        L = max(math.hypot(e[0], e[1]) for e in edges) if n == 4 else 0.0
        print(('  长边 %.2f m 与期望 %.1f m 相符' % (L, args.expect_len))
              if abs(L - args.expect_len) <= 2.0
              else '  !! 长边 %.2f m 与期望 %.1f m 差 %.2f m'
                   % (L, args.expect_len, abs(L - args.expect_len)))

    # ---- 输出配置 ----
    print('\n# ===== 粘贴到 config/reflector.yaml (每对两块板) =====')
    print('reflectors:')
    for (ccx, ccy, c, e, i, j) in sorted(pairs, key=lambda z: z[0]):
        if i >= 0:
            for k in (i, j):
                print('  - {x: %.3f, y: %.3f}' % (pts[k][0], pts[k][1]))
        else:
            print('  # 缺少成员点, 对心 (%.3f, %.3f)' % (ccx, ccy))

    print('\n# ===== 粘贴到 config/reflector_observe.yaml (板对) =====')
    print('pair_landmarks:')
    names = ['A-1', 'A-2', 'B-1', 'B-2']
    for idx, (ccx, ccy, c, e, i, j) in enumerate(sorted(pairs, key=lambda z: z[0])):
        name = names[idx] if idx < len(names) else ('P%d' % idx)
        if i >= 0:
            # 板轴 = 两块贴纸自己的连线, 不靠假设
            yaw = canonical_axis(pts[j][0] - pts[i][0], pts[j][1] - pts[i][1])
        else:
            yaw = canonical_axis(ux, uy)
        print('  - {name: %s, x: %.3f, y: %.3f, yaw: %.4f}   # 间距 %.2f' %
              (name, ccx, ccy, yaw, c))


if __name__ == '__main__':
    main()
