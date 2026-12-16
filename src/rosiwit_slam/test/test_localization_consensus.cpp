// test/test_localization_consensus.cpp
//
// 回归: 长走廊/转弯退化方向上的匹配↔融合平移新息不能算"分歧判丢".
// 实车 14004361 走廊转弯处每次丢定位: 3D 匹配沿廊(弱方向)偏 1.5~2m 但 fitness 0.98,
// 融合按 trans_update_mode=1 故意不修弱轴, 旧 consensus 用总平移新息 >1.0m 连续 30 帧 -> LOST.
#include <gtest/gtest.h>
#include <cmath>
#include "algorithms/localization/localization_consensus.h"

using namespace rosiwit_slam;

TEST(LocalizationConsensus, IgnoresUnobservableWeakAxisInnovation) {
    // 弱轴沿走廊方向 (U≈(-0.848,-0.531)); 匹配位姿沿弱轴偏 1.5m, 垂直方向只偏 0.1m.
    const double wx = -0.84752158, wy = -0.53076093;
    const double px = -wy, py = wx;   // 与弱轴垂直的可观测方向
    const double dx = wx * 1.5 + px * 0.1, dy = wy * 1.5 + py * 0.1;
    const double eff = consensusTranslationInnovation(dx, dy, wx, wy, /*ignore_weak=*/true);
    EXPECT_NEAR(eff, 0.1, 1e-6);
    // 不可退化/未忽略时必须保留完整新息, 真实位姿分歧仍能判丢.
    EXPECT_NEAR(consensusTranslationInnovation(dx, dy, wx, wy, false), std::hypot(dx, dy), 1e-6);
}

TEST(LocalizationConsensus, PreservesPerpendicularInnovation) {
    const double wx = -0.84752158, wy = -0.53076093;
    // 垂直方向偏 1.5m + 弱轴方向偏 2.0m: 忽略弱轴后仍应看到 1.5m 的可观测分歧.
    const double px = -wy, py = wx;
    const double dx = wx * 2.0 + px * 1.5;
    const double dy = wy * 2.0 + py * 1.5;
    const double eff = consensusTranslationInnovation(dx, dy, wx, wy, true);
    EXPECT_NEAR(eff, 1.5, 1e-6);
}

TEST(LocalizationConsensus, HandlesInvalidOrZeroWeakDir) {
    EXPECT_NEAR(consensusTranslationInnovation(0.3, -0.4, 0.0, 0.0, true), 0.5, 1e-9);
    EXPECT_NEAR(consensusTranslationInnovation(0.3, -0.4, 0.0, 0.0, false), 0.5, 1e-9);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
