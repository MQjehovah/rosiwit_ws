// include/slam_core/grid_merge.h
//
// 2D 栅格合并 (扩展建图): 新会话的射线证据只覆盖新扫过的区域, 旧图那块如果
// 直接丢掉观测, 栅格里会变成 unknown —— nav 把 unknown 当障碍, 扩完图旧区域
// 就走不了了。这里把旧图栅格补回去: **只填新图里 unknown 的格子**, 新图已有
// 结论 (free/occupied) 一律不覆盖。
#pragma once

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

}  // namespace rosiwit_slam
