// test/test_accept_arbitration.cpp
//
// 低分帧的接收仲裁 (include/algorithms/localization/localization_accept.h, 2026-12-04).
//
// 背景 (remap_20261203 轿厢内回放, 逐帧日志): 得分低的帧原来只问 "ICP 相对预测位姿改善了
// 没有". 车稳稳待在原处时预测已经对了, 没什么可改善, 帧反而被拒 —— 抽样里有一帧修正量
// 已连续 10 帧方向一致、改善 8% 被拒, 还有两帧改善是负的. 轿厢内 40% 的帧这样被拒,
// 而这些帧恰恰是位姿正确的最好证据.
#include <gtest/gtest.h>

#include "algorithms/localization/localization_accept.h"

using namespace rosiwit_slam;

namespace {
constexpr double kMargin = 0.1;     // residual_margin
constexpr int kConsistent = 2;      // consistent_frames
constexpr double kMinCoverage = 0.35;
LowScoreEvidence ev(double improve, int consistent_cnt, double coverage) {
    LowScoreEvidence e;
    e.improve = improve;
    e.consistent_cnt = consistent_cnt;
    e.coverage = coverage;
    return e;
}
}  // namespace

// ICP 明显更优 (残差下降 > 3×margin) 且扫描整体被地图解释: 不要求多帧一致, 直接采纳匹配位姿.
// 抓的错: 新分支抢在它前面, 把明显更好的解也当成 "保留预测位姿".
TEST(LowScoreArbitration, MatchMuchBetterIsUsed) {
    EXPECT_EQ(arbitrateLowScore(ev(0.5, 0, 0.90), kMargin, kConsistent, kMinCoverage),
              LowScoreVerdict::kUseMatch);
}

// ICP 更优 (> margin) 且修正方向连续一致: 采纳 (原有行为).
TEST(LowScoreArbitration, MatchBetterAndConsistentIsUsed) {
    EXPECT_EQ(arbitrateLowScore(ev(0.2, 2, 0.90), kMargin, kConsistent, kMinCoverage),
              LowScoreVerdict::kUseMatch);
}

// ICP 改善很大, 但整帧扫描大部分对不上地图 (不打折的覆盖率只有 0.21): 没有证据, 拒绝.
// 实测 (切图实验, 种子错 90°, 出舱后的走廊): 位姿偏 5 m, 地图只解释扫描的 20~23%, 但动态滤波
// 先删掉了 "离地图远" 的 73% 的点, 剩下的点被 ICP 对齐后残差明显下降 -> 原实现照样接收,
// 位姿错着也永远不判丢. 抓的错: 接收判据只看动态滤波之后的那部分点.
TEST(LowScoreArbitration, MatchBetterButScanUnexplainedIsRejected) {
    EXPECT_EQ(arbitrateLowScore(ev(0.5, 0, 0.21), kMargin, kConsistent, kMinCoverage),
              LowScoreVerdict::kReject);
    EXPECT_EQ(arbitrateLowScore(ev(0.2, 2, 0.21), kMargin, kConsistent, kMinCoverage),
              LowScoreVerdict::kReject);
}

// ICP 更优但修正方向还不一致: 拒绝 (原有行为, 防相似结构之间的跳变).
// 抓的错: 把 "改善够但方向不一致" 的帧放进了保留预测位姿分支.
TEST(LowScoreArbitration, MatchBetterButInconsistentIsRejected) {
    EXPECT_EQ(arbitrateLowScore(ev(0.2, 1, 0.98), kMargin, kConsistent, kMinCoverage),
              LowScoreVerdict::kReject);
}

// 轿厢实测: 车静止, 修正量已连续 10 帧方向一致, 残差改善 8% (不到 margin), 扫描 98% 被地图
// 解释 -> 预测位姿本身就是证据, 保留它. 抓的错: 改善不足时仍然拒绝 (旧行为).
TEST(LowScoreArbitration, PriorAlreadyFitsKeepsPrior) {
    EXPECT_EQ(arbitrateLowScore(ev(0.08, 10, 0.98), kMargin, kConsistent, kMinCoverage),
              LowScoreVerdict::kKeepPrior);
}

// ICP 的结果反而不如预测位姿 (改善为负): 不采纳, 保留预测位姿.
// 抓的错: 负改善被当成 "改善" 采纳了 ICP 位姿.
TEST(LowScoreArbitration, PriorBetterThanMatchKeepsPrior) {
    EXPECT_EQ(arbitrateLowScore(ev(-0.145, 0, 0.86), kMargin, kConsistent, kMinCoverage),
              LowScoreVerdict::kKeepPrior);
}

// 改善不足, 且预测位姿也解释不了扫描 (未建图区域): 没有证据, 拒绝.
// 抓的错: 保留预测位姿不检查覆盖率 -> 未建图区域永远 "吻合".
TEST(LowScoreArbitration, NoImprovementAndScanUnexplainedIsRejected) {
    EXPECT_EQ(arbitrateLowScore(ev(0.0, 5, 0.20), kMargin, kConsistent, kMinCoverage),
              LowScoreVerdict::kReject);
}

// 覆盖率不可用 (<0) 时不能按 "吻合" 放行.
TEST(LowScoreArbitration, MissingCoverageNeverKeepsPrior) {
    EXPECT_EQ(arbitrateLowScore(ev(0.0, 5, -1.0), kMargin, kConsistent, kMinCoverage),
              LowScoreVerdict::kReject);
}

// 预测位姿处残差已接近 0: 没有可改善的余地 (improve=0), 不再因 "除零保护" 被拒.
TEST(ResidualImprovement, PerfectPriorIsNothingToImprove) {
    double improve = -99.0;
    ASSERT_TRUE(residualImprovement(1e-9, 0.2, improve));
    EXPECT_DOUBLE_EQ(improve, 0.0);
}

// 改善率 = 相对下降: (0.10 - 0.05) / 0.10 = 0.5; ICP 更差时为负.
TEST(ResidualImprovement, IsRelativeDrop) {
    double improve = -99.0;
    ASSERT_TRUE(residualImprovement(0.10, 0.05, improve));
    EXPECT_NEAR(improve, 0.5, 1e-12);
    ASSERT_TRUE(residualImprovement(0.10, 0.115, improve));
    EXPECT_NEAR(improve, -0.15, 1e-12);
}

// ICP 残差无效 (<0): 无法仲裁.
TEST(ResidualImprovement, InvalidMatchResidualIsRejected) {
    double improve = -99.0;
    EXPECT_FALSE(residualImprovement(0.10, -1.0, improve));
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
