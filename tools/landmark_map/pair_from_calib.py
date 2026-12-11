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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('calib_yaml')
    ap.add_argument('--codes', default='0.20,0.29,0.41,0.50')
    ap.add_argument('--expect-spacing', type=float, default=0.0,
                    help='相邻两对之间的期望距离 (m), 例如扶梯段长 30')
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
    print('\n轴向 (%.3f, %.3f)  对心横向偏差 max=%.3f m  (共线则 ~0)' %
          (ux, uy, max(abs(v) for v in d)))
    print('沿轴坐标: ' + ', '.join('%.2f' % s[k] for k in order))
    gaps = [s[order[i + 1]] - s[order[i]] for i in range(n - 1)]
    print('相邻间距: ' + ', '.join('%.2f' % g for g in gaps))
    if args.expect_spacing > 0:
        bad = [g for g in gaps if abs(g - args.expect_spacing) > 2.0]
        if bad:
            print('!! 与期望 %.1f m 不符的间距: %s' %
                  (args.expect_spacing, ', '.join('%.1f' % b for b in bad)))
        else:
            print('OK: 相邻间距都在 %.1f ± 2 m 内' % args.expect_spacing)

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
