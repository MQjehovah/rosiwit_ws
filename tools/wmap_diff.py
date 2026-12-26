#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""工作图落盘对比: 行驶后的 map.overlay.pcd vs 行驶前的版本。

    python3 tools/wmap_diff.py <行驶前.pcd> <行驶后.pcd>
    python3 tools/wmap_diff.py <工作图.pcd>              # 只看 w 分布

认三代工作图 (按 PCD 头里的字段, 不按数值猜):
    L0  没有 w 字段, intensity 承载 w (0~255)
    L1  有 float w (0~255)
    U2  有 w + v + wm_version, w 是 0~1
输出统一成格数 (0~255 的整数) 分档, 所以三代文件可以互相比较 (例如行驶前是 L1、行驶后已升级成 U2)。

落盘时账本给每个底图点写上当前的 w, w==0 的点不写盘; 新提交的结构追加在后面。
两个文件的底图点顺序一致, 所以顺序比对 (不建大表 —— 机器内存紧):
    坐标相同 -> 存活, 比较前后的 w;  前版有而后版没有 -> 被账本判死;  后版多出来的 -> 新提交。
这是"账本是否在侵蚀底图"的确切证据 (日志里的剔除点数都是近似的, 见 drive_report.py)。
"""
import mmap
import struct
import sys

BINS = [(0, 0, 'w<=0 (落盘时应已丢弃)'), (1, 15, '1-15'), (16, 31, '16-31'), (32, 63, '32-63'), (64, 95, '64-95'),
         (96, 111, '96-111'), (112, 127, '112-127'), (128, 128, '128 (中性: 没收到证据)'), (129, 143, '129-143'),
         (144, 159, '144-159'), (160, 191, '160-191'), (192, 239, '192-239'), (240, 254, '240-254'), (255, 255, '255')]
DBINS = [(-10 ** 9, -64, '<= -64'), (-63, -33, '-63..-33'), (-32, -17, '-32..-17'), (-16, -9, '-16..-9'),
         (-8, -1, '-8..-1'), (0, 0, '0'), (1, 8, '1..8'), (9, 16, '9..16'), (17, 32, '17..32'),
         (33, 64, '33..64'), (65, 10 ** 9, '>= 65')]

# PCD 头的 TYPE 行: 新版 PCL 写字母 (F 浮点 / U 无符号 / I 有符号), 旧版写数字 (7 = FLOAT32 等)
TYPE_LETTER = {'7': 'F', '8': 'F', '2': 'U', '4': 'U', '6': 'U', '1': 'I', '3': 'I', '5': 'I'}
FMT = {'F': {4: 'f', 8: 'd'}, 'U': {1: 'B', 2: 'H', 4: 'I'}, 'I': {1: 'b', 2: 'h', 4: 'i'}}


def bin_of(w, bins):
    for k, (lo, hi, _) in enumerate(bins):
        if lo <= w <= hi:
            return k
    return len(bins) - 1


def pcd_header(mm):
    """-> (点数, 每点字节, 数据区起点, {字段名: (struct 格式, 字节偏移)})。

    按头部的 FIELDS / SIZE / TYPE / COUNT 定位字段, 不假设固定的点长 (三代工作图的点长分别是
    32 / 37 / 42 字节)。数据区起点是 'DATA ...' 那一行**之后**的换行。"""
    end = mm.find(b'\nDATA ')
    hdr = mm[:end].decode('ascii', 'replace').split('\n')

    def vals(key):
        for l in hdr:
            t = l.split()
            if t and t[0] == key:
                return t[1:]
        return []

    n = int(vals('POINTS')[0])
    names = vals('FIELDS') or vals('FIELD')
    sizes = [int(v) for v in vals('SIZE')]
    types = vals('TYPE')
    counts = [int(v) for v in vals('COUNT')] or [1] * len(names)
    if not (len(names) == len(sizes) == len(types) == len(counts)):
        raise SystemExit('PCD 头的 FIELDS / SIZE / TYPE / COUNT 个数不一致')
    fields, off = {}, 0
    for name, sz, ty, cnt in zip(names, sizes, types, counts):
        if cnt != 1:
            raise SystemExit('不支持 COUNT != 1 的字段: %s' % name)
        fields[name] = (FMT[TYPE_LETTER.get(ty, ty)][sz], off)
        off += sz
    return n, off, mm.find(b'\n', end + 1) + 1, fields


def generation(fields):
    has = set(fields)
    if 'wm_version' in has and 'v' in has and 'w' in has:
        return 'U2'
    if 'w' in has:
        return 'L1'
    return 'L0'


class WorkingMap(object):
    """一次打开的工作图: 逐点读 (x, y, z, w 的格数)。"""

    def __init__(self, path):
        self.f = open(path, 'rb')
        self.mm = mmap.mmap(self.f.fileno(), 0, access=mmap.ACCESS_READ)
        self.n, self.step, self.body, fields = pcd_header(self.mm)
        for k in ('x', 'y', 'z'):
            if k not in fields or fields[k][0] != 'f':
                raise SystemExit('%s: 字段 %s 不是 FLOAT32 (%s)' % (path, k, sorted(fields)))
        # 三代的 x、y、z 都是开头连续的三个 float
        self.xo = fields['x'][1]
        if fields['y'][1] != self.xo + 4 or fields['z'][1] != self.xo + 8:
            raise SystemExit('%s: x / y / z 不连续, 无法按 3f 读取' % path)
        self.gen = generation(fields)
        if self.gen == 'U2':
            wname, self.scale = 'w', 255.0      # 0~1 -> 格数
        elif self.gen == 'L1':
            wname, self.scale = 'w', 1.0
        else:
            wname, self.scale = 'intensity', 1.0
        if fields[wname][0] != 'f':
            raise SystemExit('%s: 承载 w 的字段 %s 不是 FLOAT32' % (path, wname))
        self.wo = fields[wname][1]
        self.xyz = struct.Struct('<3f')
        self.wst = struct.Struct('<f')

    def close(self):
        self.mm.close()
        self.f.close()

    def pt(self, i):
        """-> (x, y, z, w 的格数)。w 四舍五入到格; L1 里的非整数 w (如 128.5) 也落到最近的格。"""
        base = self.body + i * self.step
        x, y, z = self.xyz.unpack_from(self.mm, base + self.xo)
        w = self.wst.unpack_from(self.mm, base + self.wo)[0] * self.scale
        return x, y, z, int(round(w))


def main():
    a = WorkingMap(sys.argv[1])
    two = len(sys.argv) > 2
    if two:
        b = WorkingMap(sys.argv[2])
        print('%s (%d 点, %s)   vs   %s (%d 点, %s)' % (
            sys.argv[1].split('/')[-1], a.n, a.gen, sys.argv[2].split('/')[-1], b.n, b.gen))
    else:
        print('%s (%d 点, %s)' % (sys.argv[1].split('/')[-1], a.n, a.gen))
    na, nb = a.n, (b.n if two else 0)
    ha = [0] * len(BINS)
    if two:
        hb, hd = [0] * len(BINS), [0] * len(DBINS)
    alive = dead = added = desync = 0
    dead_cells, dead_list, added_cells = {}, [], {}
    i = j = 0
    while i < na and (not two or j < nb):
        x1, y1, z1, w1 = a.pt(i)
        if not two:
            ha[bin_of(w1, BINS)] += 1
            i += 1
            continue
        x2, y2, z2, w2 = b.pt(j)
        if x1 == x2 and y1 == y2 and z1 == z2:
            alive += 1
            ha[bin_of(w1, BINS)] += 1
            hb[bin_of(w2, BINS)] += 1
            hd[bin_of(w2 - w1, DBINS)] += 1
            i += 1
            j += 1
            continue
        # 不一致: 看新版是否与"前版的下一个点"对上 (= 前版这个点被判死), 或前版与"新版的下一个点"对上 (= 插入了新点)
        if i + 1 < na:
            nxt_a = a.pt(i + 1)
            if nxt_a[:3] == (x2, y2, z2):
                dead += 1
                dead_list.append((x1, y1, z1, w1))
                key = (int(x1 // 5) * 5, int(y1 // 5) * 5)
                dead_cells[key] = dead_cells.get(key, 0) + 1
                i += 1
                continue
        if j + 1 < nb:
            nxt_b = b.pt(j + 1)
            if (x1, y1, z1) == nxt_b[:3]:
                added += 1
                key = (int(x2 // 5) * 5, int(y2 // 5) * 5)
                added_cells[key] = added_cells.get(key, 0) + 1
                j += 1
                continue
        desync += 1
        if desync <= 5:
            print('  [错位] 前版 #%d (%.3f, %.3f, %.3f) w=%d   后版 #%d (%.3f, %.3f, %.3f) w=%d' % (
                i, x1, y1, z1, w1, j, x2, y2, z2, w2))
        i += 1
        j += 1
    if two:
        dead += na - i
        added += nb - j
        print('存活 %d   判死(被丢弃) %d   新增 %d   无法对齐 %d' % (alive, dead, added, desync))
        print('\n%-28s %12s %12s' % ('底图点的 w', '行驶前', '行驶后'))
        for k, (lo, hi, name) in enumerate(BINS):
            print('  %-26s %12d %12d   %6.2f%% -> %6.2f%%' % (name, ha[k], hb[k], 100.0 * ha[k] / max(1, alive),
                                                           100.0 * hb[k] / max(1, alive)))
        print('\n这一趟每个底图点的 w 变化 (共 %d 点):' % alive)
        for k, (lo, hi, name) in enumerate(DBINS):
            print('  %-10s %12d  %6.2f%%' % (name, hd[k], 100.0 * hd[k] / max(1, alive)))
        up = sum(hd[6:])
        down = sum(hd[:5])
        print('  -> 上升 %d (%.1f%%)   不变 %d (%.1f%%)   下降 %d (%.1f%%)' % (
            up, 100.0 * up / max(1, alive), hd[5], 100.0 * hd[5] / max(1, alive), down, 100.0 * down / max(1, alive)))
    else:
        print('\n%-28s %12s' % ('底图点的 w', '点数'))
        for k, (lo, hi, name) in enumerate(BINS):
            print('  %-26s %12d  %6.2f%%' % (name, ha[k], 100.0 * ha[k] / max(1, na)))
    if dead_list:
        print('\n判死点位置 (5m 网格, 最多的 12 格; 共 %d 格):' % len(dead_cells))
        for key, v in sorted(dead_cells.items(), key=lambda kv: -kv[1])[:12]:
            print('  x[%3d,%3d) y[%3d,%3d): %6d' % (key[0], key[0] + 5, key[1], key[1] + 5, v))
        zs = sorted(p[2] for p in dead_list)
        ws = sorted(p[3] for p in dead_list)
        print('  高度 z: 最小 %.2f  中位 %.2f  最大 %.2f ;  行驶前的 w: 最小 %d  中位 %d  最大 %d' % (
            zs[0], zs[len(zs) // 2], zs[-1], ws[0], ws[len(ws) // 2], ws[-1]))
        print('  判死点数 / 网格数 = %d / %d (平均每格 %.1f; 真有东西被挪走应是少数几格里的密集簇, 侵蚀则是沿墙散布)' % (
            len(dead_list), len(dead_cells), float(len(dead_list)) / max(1, len(dead_cells))))
    if added_cells:
        print('\n新增点位置 (5m 网格, 最多的 10 格; 共 %d 点 / %d 格):' % (added, len(added_cells)))
        for key, v in sorted(added_cells.items(), key=lambda kv: -kv[1])[:10]:
            print('  x[%3d,%3d) y[%3d,%3d): %6d' % (key[0], key[0] + 5, key[1], key[1] + 5, v))


if __name__ == '__main__':
    main()
