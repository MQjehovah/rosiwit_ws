#include <gtest/gtest.h>

#include <cmath>

#include "algorithms/localization/axis_search.h"

using namespace rosiwit_slam;

namespace {
AxisSearchSpec spec() {
    AxisSearchSpec s;
    s.radius = 3.0;
    s.step = 0.2;
    s.yaw_half_deg = 3.0;
    s.yaw_step_deg = 3.0;
    s.keep = 2;
    s.min_margin = 1.2;
    s.min_score = 0.35;
    return s;
}
}  // namespace

// 单峰: 最优偏移要落在真值附近, 且峰值判据成立。
TEST(AxisSearch, FindsSinglePeak) {
    const double truth = 1.6;
    auto score = [&](double off, double yaw) {
        return 0.9 * std::exp(-std::pow(off - truth, 2) / (2 * 0.25 * 0.25)) *
               std::exp(-std::pow(yaw, 2) / (2 * 2.0 * 2.0));
    };
    const auto r = selectAxisCandidates(spec(), score);
    ASSERT_FALSE(r.cands.empty());
    EXPECT_NEAR(r.cands[0].offset, truth, 0.25);
    EXPECT_TRUE(r.peak_ok);
    EXPECT_GE(r.best_score, 0.8);
}

// 平坦分数 (走廊里沿轴滑动拟合度不变): 不能声称找到峰。
TEST(AxisSearch, FlatScoreHasNoPeak) {
    auto score = [](double, double) { return 0.8; };
    const auto r = selectAxisCandidates(spec(), score);
    EXPECT_FALSE(r.peak_ok);
}

// 两个等高峰 (重复门框/等距结构): 峰不唯一, 必须拒绝自动采纳。
TEST(AxisSearch, AmbiguousDoublePeakRejected) {
    auto score = [](double off, double yaw) {
        const double a = std::exp(-std::pow(off - 1.0, 2) / (2 * 0.15 * 0.15));
        const double b = std::exp(-std::pow(off + 1.0, 2) / (2 * 0.15 * 0.15));
        return 0.9 * std::max(a, b) * std::exp(-std::pow(yaw, 2) / (2 * 2.0 * 2.0));
    };
    const auto r = selectAxisCandidates(spec(), score);
    EXPECT_FALSE(r.peak_ok);
    EXPECT_GE(r.cands.size(), 2u);
}

// 低分 (< min_score) 不进候选。
TEST(AxisSearch, LowScoreRejected) {
    auto score = [](double, double) { return 0.2; };
    const auto r = selectAxisCandidates(spec(), score);
    EXPECT_TRUE(r.cands.empty());
    EXPECT_FALSE(r.peak_ok);
}

// 候选必须按分数降序, 且互相去重 (同一峰只留一个)。
TEST(AxisSearch, CandidatesSortedAndDeduped) {
    auto score = [](double off, double yaw) {
        return 0.5 + 0.4 * std::exp(-std::pow(off - 2.0, 2) / (2 * 0.1 * 0.1)) *
                         std::exp(-std::pow(yaw, 2) / (2 * 1.0 * 1.0));
    };
    const auto r = selectAxisCandidates(spec(), score);
    ASSERT_FALSE(r.cands.empty());
    for (size_t i = 1; i < r.cands.size(); ++i) {
        EXPECT_GE(r.cands[i - 1].score, r.cands[i].score);
        EXPECT_GT(std::fabs(r.cands[i].offset - r.cands[i - 1].offset), 0.1);
    }
}

// 空/非有限分数: 不崩, 不产生候选。
TEST(AxisSearch, NaNScoresIgnored) {
    auto score = [](double off, double) {
        return off > 0 ? std::numeric_limits<double>::quiet_NaN() : 0.9;
    };
    const auto r = selectAxisCandidates(spec(), score);
    for (const auto& c : r.cands) EXPECT_TRUE(std::isfinite(c.score));
}
