// include/algorithms/localization/axis_search.h
//
// 沿弱轴 1D 搜索的候选选择 (2026-11-30 长走廊, Step 3).
//
// 走廊里唯一缺的是"纵向"信息: 横向/yaw 由墙约束, 沿廊方向不可观测。
// 所以纠偏不需要 2D 网格 × 多个 GICP, 只需要沿弱轴的一维搜索:
//   - 候选 = 沿弱轴的偏移 (offset) × 小范围 yaw;
//   - 打分由调用方提供 (工作图投影栅格的命中率 / 轴向面权重);
//   - 本文件只负责: 扫描候选、去重、排序、以及"峰是否唯一"的判据。
//
// 关键判据是 peak_ok: 走廊里沿轴滑动时分数几乎不变 (没有峰), 或者出现
// 等距门框的两个等高峰 (峰不唯一) —— 这两种情况都必须拒绝自动采纳,
// 否则就是在"猜一个位置"。只有单峰且明显高于次峰, 才允许上层注入位姿。
//
// 纯 std, 无 Eigen/PCL 依赖, 便于离线单测。
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace rosiwit_slam {

struct AxisSearchSpec {
    double radius = 3.0;        // 沿轴搜索半径 (m)
    double step = 0.2;          // 平移步长 (m)
    double yaw_half_deg = 3.0;  // yaw 搜索半窗
    double yaw_step_deg = 3.0;  // yaw 步长
    int    keep = 2;            // 保留候选数 (精配用)
    double min_margin = 1.2;    // 最高分/次高分 >= 此值才算"单峰"
    double min_score = 0.35;    // 低于此分不进候选
};

struct AxisCandidate {
    double offset = 0.0;    // 沿弱轴偏移 (m, 有符号)
    double yaw_deg = 0.0;   // 附加 yaw (deg)
    double score = 0.0;     // 粗筛分数 [0,1]
};

struct AxisSearchResult {
    std::vector<AxisCandidate> cands;   // 降序, 最多 keep 个
    double best_score = -1.0;
    double second_score = -1.0;         // 去重后的次高分 (<0 = 没有)
    bool   peak_ok = false;             // 单峰 + 超过 min_score + 峰比达标
    int    evaluated = 0;
};

/// @param score (offset, yaw_deg) -> [0,1]; 非有限值视为无效候选。
template <typename ScoreFn>
AxisSearchResult selectAxisCandidates(const AxisSearchSpec& spec, ScoreFn score) {
    AxisSearchResult out;
    const double step = std::max(1e-3, spec.step);
    const double radius = std::max(0.0, spec.radius);
    const double yaw_step = std::max(0.5, spec.yaw_step_deg);
    const double yaw_half = std::max(0.0, spec.yaw_half_deg);
    const int n = static_cast<int>(std::floor(radius / step + 1e-9));

    std::vector<AxisCandidate> all;
    all.reserve(static_cast<size_t>(2 * n + 1) *
                static_cast<size_t>(std::floor(2.0 * yaw_half / yaw_step + 1e-9) + 1));
    for (double yaw = -yaw_half; yaw <= yaw_half + 1e-9; yaw += yaw_step) {
        for (int i = -n; i <= n; ++i) {
            const double off = i * step;
            const double s = score(off, yaw);
            ++out.evaluated;
            if (!std::isfinite(s) || s < spec.min_score) continue;
            AxisCandidate c;
            c.offset = off;
            c.yaw_deg = yaw;
            c.score = s;
            all.push_back(c);
        }
    }
    if (all.empty()) return out;

    std::sort(all.begin(), all.end(),
              [](const AxisCandidate& a, const AxisCandidate& b) { return a.score > b.score; });

    // 去重: 同一峰 (偏移相近 + yaw 相近) 只保留最高分那一个。
    const double dedup_off = step * 0.75;
    const double dedup_yaw = yaw_step * 0.75;
    for (const auto& c : all) {
        bool dup = false;
        for (const auto& k : out.cands) {
            if (std::fabs(c.offset - k.offset) < dedup_off &&
                std::fabs(c.yaw_deg - k.yaw_deg) < dedup_yaw) {
                dup = true;
                break;
            }
        }
        if (dup) continue;
        out.cands.push_back(c);
        if (static_cast<int>(out.cands.size()) >= std::max(1, spec.keep)) break;
    }
    if (out.cands.empty()) return out;

    out.best_score = out.cands[0].score;
    if (out.cands.size() > 1) out.second_score = out.cands[1].score;
    out.peak_ok = out.best_score >= spec.min_score &&
                  (out.second_score < 0.0 || out.best_score >= out.second_score * spec.min_margin);
    return out;
}

}  // namespace rosiwit_slam
