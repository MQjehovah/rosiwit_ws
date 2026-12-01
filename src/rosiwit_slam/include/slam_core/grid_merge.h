// include/slam_core/grid_merge.h
//
// 2D 栅格合并 (扩展建图): 新会话的射线证据只覆盖新扫过的区域, 旧图那块如果
// 直接丢掉观测, 栅格里会变成 unknown —— nav 把 unknown 当障碍, 扩完图旧区域
// 就走不了了。这里把旧图栅格补回去: **只填新图里 unknown 的格子**, 新图已有
// 结论 (free/occupied) 一律不覆盖。
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "slam_core/slam_types.h"

namespace rosiwit_slam {

/// 把 prior 栅格叠到 cur 上 (就地修改 cur)。
/// 两个栅格可以有不同分辨率/原点; 逐旧格取样, 落到 cur 的 unknown 格上。
/// @return 实际填充的格子数
inline size_t overlayGrid(GridInfo& cur, const GridInfo& prior) {
    if (cur.data.empty() || cur.width <= 0 || cur.height <= 0 || cur.resolution <= 0.0) {
        return 0;
    }
    if (prior.data.empty() || prior.width <= 0 || prior.height <= 0 || prior.resolution <= 0.0) {
        return 0;
    }
    size_t copied = 0;
    for (int y = 0; y < prior.height; ++y) {
        // 旧格覆盖的世界区间 [y0, y1) -> 新图里对应的行区间 (分辨率不同也按覆盖面积填)
        const double wy0 = prior.origin_y + y * prior.resolution;
        const double wy1 = wy0 + prior.resolution;
        const int ny0 = static_cast<int>(std::floor((wy0 - cur.origin_y) / cur.resolution));
        const int ny1 = static_cast<int>(
            std::floor((wy1 - cur.origin_y) / cur.resolution - 1e-9));
        if (ny1 < 0 || ny0 >= cur.height) continue;
        for (int x = 0; x < prior.width; ++x) {
            const int8_t v = prior.data[static_cast<size_t>(y) * static_cast<size_t>(prior.width) + x];
            if (v < 0) continue;   // 旧图也是 unknown
            const double wx0 = prior.origin_x + x * prior.resolution;
            const double wx1 = wx0 + prior.resolution;
            const int nx0 = static_cast<int>(std::floor((wx0 - cur.origin_x) / cur.resolution));
            const int nx1 = static_cast<int>(
                std::floor((wx1 - cur.origin_x) / cur.resolution - 1e-9));
            if (nx1 < 0 || nx0 >= cur.width) continue;
            for (int ny = std::max(0, ny0); ny <= std::min(cur.height - 1, ny1); ++ny) {
                const size_t row = static_cast<size_t>(ny) * static_cast<size_t>(cur.width);
                for (int nx = std::max(0, nx0); nx <= std::min(cur.width - 1, nx1); ++nx) {
                    int8_t& dst = cur.data[row + static_cast<size_t>(nx)];
                    if (dst >= 0) continue;   // 新图已有结论 -> 不覆盖
                    dst = v;
                    ++copied;
                }
            }
        }
    }
    return copied;
}

/// 把 cur 的画布扩到 "cur ∪ prior" 的世界范围, 再把 prior 补进 cur 的 unknown 格。
///
/// 为什么需要: 扩图存盘时 cur 只由**本会话**的射线证据生成 (画布=新扫区域的点云外框),
/// 旧图区域整块落在画布外 —— 只 overlay 不扩画布会把一张几百米的图缩成几十米
/// (实机 2026-12-01: 原图 268x625m, 存出来 40x46m, 旧区域全丢)。
/// @return 实际填充的格子数 (扩画布复制 cur 的格子不计)
inline size_t unionGrid(GridInfo& cur, const GridInfo& prior) {
    if (prior.data.empty() || prior.width <= 0 || prior.height <= 0 || prior.resolution <= 0.0) {
        return 0;
    }
    if (cur.data.empty() || cur.width <= 0 || cur.height <= 0 || cur.resolution <= 0.0) {
        cur = prior;
        return static_cast<size_t>(prior.width) * static_cast<size_t>(prior.height);
    }
    const double res = cur.resolution;
    const double cx0 = cur.origin_x;
    const double cy0 = cur.origin_y;
    const double cx1 = cx0 + cur.width * res;
    const double cy1 = cy0 + cur.height * res;
    const double px0 = prior.origin_x;
    const double py0 = prior.origin_y;
    const double px1 = px0 + prior.width * prior.resolution;
    const double py1 = py0 + prior.height * prior.resolution;
    const double x0 = std::min(cx0, px0);
    const double y0 = std::min(cy0, py0);
    const double x1 = std::max(cx1, px1);
    const double y1 = std::max(cy1, py1);
    const int w = static_cast<int>(std::ceil((x1 - x0) / res - 1e-9));
    const int h = static_cast<int>(std::ceil((y1 - y0) / res - 1e-9));
    if (w <= 0 || h <= 0) return 0;
    if (w == cur.width && h == cur.height &&
        std::fabs(x0 - cx0) < 1e-9 && std::fabs(y0 - cy0) < 1e-9) {
        return overlayGrid(cur, prior);   // 画布已经够大
    }
    GridInfo grown;
    grown.width = w;
    grown.height = h;
    grown.resolution = res;
    grown.origin_x = x0;
    grown.origin_y = y0;
    grown.data.assign(static_cast<size_t>(w) * static_cast<size_t>(h), -1);
    const int dx = static_cast<int>(std::lround((cx0 - x0) / res));
    const int dy = static_cast<int>(std::lround((cy0 - y0) / res));
    for (int y = 0; y < cur.height; ++y) {
        const int gy = y + dy;
        if (gy < 0 || gy >= h) continue;
        const size_t src_row = static_cast<size_t>(y) * static_cast<size_t>(cur.width);
        const size_t dst_row = static_cast<size_t>(gy) * static_cast<size_t>(w);
        for (int x = 0; x < cur.width; ++x) {
            const int gx = x + dx;
            if (gx < 0 || gx >= w) continue;
            grown.data[dst_row + static_cast<size_t>(gx)] = cur.data[src_row + static_cast<size_t>(x)];
        }
    }
    cur = std::move(grown);
    return overlayGrid(cur, prior);
}

}  // namespace rosiwit_slam
