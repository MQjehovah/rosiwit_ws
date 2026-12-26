// test/test_map_evidence.cpp
//
// 工作图证据内核的契约（任务书 2.2；T01 与 T02 的数值部分）：
//   公开的 W 是 0～1；255 格的整数运算只存在于内核。这里每个用例都可以在不构造维护器的情况下运行。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "slam_core/map_evidence.h"

using namespace rosiwit_slam::map_evidence;

namespace {
constexpr float kT = kTickUnit;
}

// T01：W 从 0 到 255、步长从 −8 到 8，共 256×17 组。归一化之后还原成整数，必须与整数格上的运算完全一致。
TEST(MapEvidence, EveryTickAndStepRestoresTheInteger) {
    for (int t = 0; t <= 255; ++t) {
        for (int s = -8; s <= 8; ++s) {
            const float w = ticksToW(t);
            const float got = s >= 0 ? applyHit(w, s) : applyFree(w, -s);
            EXPECT_EQ(wToTicks(got), std::min(255, std::max(0, t + s))) << "ticks=" << t << " step=" << s;
        }
    }
}

// T01：63/64、127/128、254/255 三处门限的两侧。
TEST(MapEvidence, GatesSitOnBothSidesOfTheOldNumbers) {
    EXPECT_FALSE(passesGate(63 * kT, kBaseMatchFloor));
    EXPECT_TRUE(passesGate(64 * kT, kBaseMatchFloor));
    EXPECT_FALSE(passesGate(127 * kT, kDefaultAnchorW));
    EXPECT_TRUE(passesGate(128 * kT, kDefaultAnchorW));
    EXPECT_FALSE(passesGate(254 * kT, kMaxW));
    EXPECT_TRUE(passesGate(1.0f, kMaxW));
}

// T01：无效输入不改任何东西，更不会被换成默认值（“不触发补种”）。
TEST(MapEvidence, InvalidInputChangesNothing) {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    EXPECT_TRUE(std::isnan(applyHit(nan, 8)));
    EXPECT_TRUE(std::isnan(applyFree(nan, 8)));
    EXPECT_TRUE(std::isinf(applyHit(inf, 8)));
    EXPECT_TRUE(std::isinf(applyFree(inf, 8)));
    EXPECT_FLOAT_EQ(applyHit(128 * kT, 0), 128 * kT);    // 步长不是正数：不改
    EXPECT_FLOAT_EQ(applyFree(128 * kT, -3), 128 * kT);
    EXPECT_FLOAT_EQ(applyHit(-0.5f, 8), -0.5f);          // 越界的 W 原样返回
    EXPECT_FALSE(isUnitW(nan));
    EXPECT_FALSE(isUnitW(inf));
    EXPECT_FALSE(isUnitW(-0.1f));
    EXPECT_FALSE(isUnitW(1.5f));
    EXPECT_EQ(wToTicks(-0.1f), -1);
    EXPECT_EQ(wToTicks(1.5f), -1);
    EXPECT_EQ(wToTicks(nan), -1);
}

// T02：σ_free = 0.05、满票 8 时，横距样例单次扣 6、4、2、1、0 格。0 格不扣。
TEST(MapEvidence, LateralDistanceGivesSixFourTwoOneZeroTicks) {
    const std::vector<std::pair<double, int>> cases = {
        {0.0, 8}, {0.02, 6}, {0.03, 4}, {0.04, 2}, {0.05, 1}, {0.058, 0}, {0.06, 0}};
    for (const auto& c : cases)
        EXPECT_EQ(stepTicks(c.first, 0.05, 8), c.second) << "x=" << c.first;
    EXPECT_EQ(stepTicks(0.0, 0.05, 1), 1);                       // 类默认的满票 1 格
    EXPECT_EQ(stepTicks(-0.01, 0.05, 8), 0);                     // 负距离：无证据
    EXPECT_EQ(stepTicks(0.01, 0.0, 8), 0);                       // σ 无效：无证据
}

// T02：满票穿透，128/255 正好 16 次归零，255/255 需要 32 次。
TEST(MapEvidence, FullVotesReachZeroInSixteenAndThirtyTwo) {
    float w = ticksToW(128);
    for (int i = 1; i <= 16; ++i) {
        w = applyFree(w, 8);
        if (i < 16) EXPECT_GT(w, 0.0f) << "after " << i << " votes";
    }
    EXPECT_FLOAT_EQ(w, 0.0f);

    w = kMaxW;
    for (int i = 1; i <= 32; ++i) {
        w = applyFree(w, 8);
        if (i < 32) EXPECT_GT(w, 0.0f) << "after " << i << " votes";
    }
    EXPECT_FLOAT_EQ(w, 0.0f);

    EXPECT_FLOAT_EQ(applyHit(kMaxW, 8), kMaxW);                // 饱和上限
    EXPECT_FLOAT_EQ(applyHit(ticksToW(254), 8), kMaxW);
}

// 旧图（L1）里的 W 可以是非整数：沿用旧规则——命中先截断再加，穿透减完保留小数，减到 0 以下归零。
TEST(MapEvidence, LegacyNonIntegerWeightKeepsOldVoteRules) {
    const float w = 128.5f * kT;
    EXPECT_FLOAT_EQ(applyHit(w, 8), 136 * kT);        // int(128.5) + 8，不是 136.5
    EXPECT_FLOAT_EQ(applyFree(w, 8), 120.5f * kT);    // 128.5 − 8，小数保留
    EXPECT_FLOAT_EQ(applyFree(4.5f * kT, 8), 0.0f);   // 减到 0 以下归零
    EXPECT_FLOAT_EQ(applyHit(254.5f * kT, 8), kMaxW); // 截断后饱和
}

TEST(MapEvidence, GainTicksRoundAndReject) {
    EXPECT_EQ(gainTicks(8.0 * kT), 8);
    EXPECT_EQ(gainTicks(8.0 / 255.0), 8);
    EXPECT_EQ(gainTicks(1.0 * kT), 1);
    EXPECT_EQ(gainTicks(1.0), 255);
    EXPECT_EQ(gainTicks(0.0), 0);
    EXPECT_EQ(gainTicks(-1.0), 0);
    EXPECT_EQ(gainTicks(std::numeric_limits<double>::quiet_NaN()), 0);
    EXPECT_EQ(gainTicks(std::numeric_limits<double>::infinity()), 0);
}

TEST(MapEvidence, ConstantsAreTheOldNumbersOver255) {
    EXPECT_FLOAT_EQ(kBaseMatchFloor, 64.0f / 255.0f);
    EXPECT_FLOAT_EQ(kDefaultBaseW, 128.0f / 255.0f);
    EXPECT_FLOAT_EQ(kDefaultAnchorW, 128.0f / 255.0f);
    EXPECT_FLOAT_EQ(kDefaultMatchWMin, 128.0f / 255.0f);
    EXPECT_FLOAT_EQ(kDefaultTargetWMin, 16.0f / 255.0f);
    EXPECT_FLOAT_EQ(kOneTickGain, 1.0f / 255.0f);
    EXPECT_FLOAT_EQ(kStaticMarkW, 128.0f / 255.0f);
    EXPECT_FLOAT_EQ(kLegacyScale, 255.0f);
    EXPECT_EQ(kMaxTicks, 255);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
