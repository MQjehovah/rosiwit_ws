// include/algorithms/localization/recovery_sanity.h
//
// 有界恢复候选的合理性检查 (2026-12-03).
//
// 背景 (14004361 实机 13:16): 在地图空白区判丢后, 网格恢复在多起点里挑了一个
// fitness 最高的解, 位姿锁进货架内部 (-12.8, -16.6) —— 几何重合度很高 (正好是
// 货架自己的点), 但机器人物理上不可能站在那里。恢复搜索只看重合度, 就会把
// "走进实心结构"当成好解。
//
// 做法: 用工作图在机器人高度带的点建一张平面占用栅格。候选位置周围 3×3 格中
// 被占据的格数达到 solid_cells (默认 6/9) 即判"落在实心区" —— 货架内部 9 格全满,
// 贴墙/擦边只有 2~3 格, 不会误伤正常贴墙位姿 (那里机器人中心在通道里)。
//
// 另外提供 fitness 的"近距优先"打分: 恢复是从当前位置附近找回位姿, 同样 fitness
// 时离预测越近越可信 (别名/双重结构里远处那道"更漂亮"的墙不该赢)。
//
// 纯 Eigen + std, 便于离线单测。
#pragma once

#include <Eigen/Eigen>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace rosiwit_slam {

struct RecoverySanityConfig {
    int    solid_cells = 6;      // 3×3 邻域里被占据的格数 >= 此值 -> 实心区; <=0 = 关闭
    double near_weight = 0.03;   // fitness 的近距奖励权重 (每 dist/radius); 0 = 关闭
};

class RecoverySanity {
public:
    void configure(const RecoverySanityConfig& cfg) { m_cfg = cfg; }

    /// 建立以 (ox, oy) 为原点、cell 为边长的 w×h 占用栅格 (内容清零)。
    void resize(int w, int h, double ox, double oy, double cell) {
        m_w = std::max(0, w);
        m_h = std::max(0, h);
        m_ox = ox;
        m_oy = oy;
        m_cell = std::max(1e-6, cell);
        m_occ.assign(static_cast<size_t>(m_w) * static_cast<size_t>(m_h), 0);
    }

    bool valid() const { return m_w > 0 && m_h > 0 && !m_occ.empty(); }

    /// 记录一个工作图点 (只该传机器人高度带的点, 地面/天花板会污染占用)。
    void addPoint(double x, double y) {
        if (!valid() || !std::isfinite(x) || !std::isfinite(y)) return;
        const int ix = static_cast<int>(std::floor((x - m_ox) / m_cell));
        const int iy = static_cast<int>(std::floor((y - m_oy) / m_cell));
        if (ix < 0 || iy < 0 || ix >= m_w || iy >= m_h) return;
        m_occ[static_cast<size_t>(iy) * static_cast<size_t>(m_w) + static_cast<size_t>(ix)] = 1;
    }

    /// 候选位置是否落在实心结构里 (3×3 邻域占据格数)。栅格外按"不实心"处理:
    /// 搜索半径外的候选在这里没建栅格, 由 fitness 和其它门控负责。
    bool isSolid(double x, double y) const {
        if (!valid() || m_cfg.solid_cells <= 0) return false;
        if (!std::isfinite(x) || !std::isfinite(y)) return false;
        const int ix = static_cast<int>(std::floor((x - m_ox) / m_cell));
        const int iy = static_cast<int>(std::floor((y - m_oy) / m_cell));
        if (ix < 0 || iy < 0 || ix >= m_w || iy >= m_h) return false;
        int filled = 0;
        for (int j = iy - 1; j <= iy + 1; ++j) {
            if (j < 0 || j >= m_h) continue;
            for (int i = ix - 1; i <= ix + 1; ++i) {
                if (i < 0 || i >= m_w) continue;
                filled += m_occ[static_cast<size_t>(j) * static_cast<size_t>(m_w) +
                               static_cast<size_t>(i)];
            }
        }
        return filled >= m_cfg.solid_cells;
    }

    /// 恢复候选打分: fitness 相近时优先离预测近的。radius 是搜索半径。
    double score(double fitness, double dist, double radius) const {
        if (m_cfg.near_weight <= 0.0) return fitness;
        return fitness - m_cfg.near_weight * std::max(0.0, dist) /
                             std::max(radius, 1e-6);
    }

private:
    RecoverySanityConfig m_cfg{};
    int m_w = 0;
    int m_h = 0;
    double m_ox = 0.0;
    double m_oy = 0.0;
    double m_cell = 0.2;
    std::vector<uint8_t> m_occ;
};

}  // namespace rosiwit_slam
