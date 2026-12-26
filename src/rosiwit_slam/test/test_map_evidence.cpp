// test/test_map_evidence.cpp
//
// 工作图证据内核的契约（任务书 2.2；T01 与 T02 的数值部分）：
//   公开的 W 是 0～1；255 格的整数运算只存在于内核。这里每个用例都可以在不构造维护器的情况下运行。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include <string>

#include <yaml-cpp/yaml.h>

#include "slam_core/map_evidence.h"
#include "slam_core/map_weight_config.h"

using namespace rosiwit_slam::map_evidence;
using rosiwit_slam::map_weight_config::normalizeLayer;

namespace {
constexpr float kT = kTickUnit;

double wOf(const YAML::Node& n, const char* key) { return n[key].as<double>(); }

bool contains(const std::vector<std::string>& v, const std::string& needle) {
    for (const auto& s : v)
        if (s.find(needle) != std::string::npos) return true;
    return false;
}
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

// ---- 配置的单位标识与逐键校验（任务书 2.3；T03）。每一层 YAML 按它自己的 weight_scale 换算一次 ----

// 旧 YAML 里没有 weight_scale：显式的 1 是一格（1/255），不是满分。不是 W 的键原样不动。
TEST(MapWeightConfig, LegacyExplicitOneIsOneTick) {
    YAML::Node n = YAML::Load("persistency_hit_gain: 1\npersistency_anchor: 1\nmax_rmse: 0.2\n");
    const auto r = normalizeLayer(n);
    EXPECT_TRUE(r.rejected.empty());
    EXPECT_NEAR(wOf(n, "persistency_hit_gain"), 1.0 / 255.0, 1e-12);
    EXPECT_NEAR(wOf(n, "persistency_anchor"), 1.0 / 255.0, 1e-12);
    EXPECT_EQ(n["weight_scale"].as<std::string>(), "unit");   // 换算之后这一层标成新单位
    EXPECT_DOUBLE_EQ(wOf(n, "max_rmse"), 0.2);
}

TEST(MapWeightConfig, LegacyExplicitEightIsConverted) {
    YAML::Node n = YAML::Load(
        "persistency_hit_gain: 8\nbase_voxel_w: 128\nmatch_w_min: 128\ntarget_w_min: 16\n");
    const auto r = normalizeLayer(n);
    EXPECT_TRUE(r.rejected.empty());
    EXPECT_TRUE(r.notices.empty());
    EXPECT_NEAR(wOf(n, "persistency_hit_gain"), 8.0 / 255.0, 1e-12);
    EXPECT_NEAR(wOf(n, "base_voxel_w"), 128.0 / 255.0, 1e-12);
    EXPECT_NEAR(wOf(n, "match_w_min"), 128.0 / 255.0, 1e-12);
    EXPECT_NEAR(wOf(n, "target_w_min"), 16.0 / 255.0, 1e-12);
}

TEST(MapWeightConfig, UnitExplicitOneIsNotConvertedTwice) {
    YAML::Node n = YAML::Load("weight_scale: unit\npersistency_hit_gain: 1.0\nmatch_w_min: 0.5019607843137255\n");
    const auto r = normalizeLayer(n);
    EXPECT_TRUE(r.rejected.empty());
    EXPECT_DOUBLE_EQ(wOf(n, "persistency_hit_gain"), 1.0);
    EXPECT_NEAR(wOf(n, "match_w_min"), 128.0 / 255.0, 1e-12);
}

TEST(MapWeightConfig, UnitConflictIsRejectedPerKey) {
    YAML::Node n = YAML::Load("weight_scale: unit\npersistency_hit_gain: 8\nbase_voxel_w: 0.5\n");
    const auto r = normalizeLayer(n);
    ASSERT_EQ(r.rejected.size(), 1u);
    EXPECT_TRUE(contains(r.rejected, "persistency_hit_gain"));
    EXPECT_FALSE(n["persistency_hit_gain"]);                   // 被拒绝的键移除：上层或代码默认值生效
    EXPECT_DOUBLE_EQ(wOf(n, "base_voxel_w"), 0.5);             // 其余键照常
}

TEST(MapWeightConfig, OutOfRangeAndNonFiniteAreRejected) {
    for (const char* bad : {"-1", "2", ".nan", ".inf", "not_a_number"}) {
        YAML::Node n = YAML::Load(std::string("weight_scale: unit\nbase_voxel_w: ") + bad);
        const auto r = normalizeLayer(n);
        EXPECT_EQ(r.rejected.size(), 1u) << bad;
        EXPECT_TRUE(contains(r.rejected, "base_voxel_w")) << bad;
        EXPECT_FALSE(n["base_voxel_w"]) << bad;
    }
    YAML::Node legacy = YAML::Load("base_voxel_w: 300");       // 旧刻度最大 255
    EXPECT_EQ(normalizeLayer(legacy).rejected.size(), 1u);
}

TEST(MapWeightConfig, UnknownUnitRejectsEveryWeightKey) {
    YAML::Node n = YAML::Load("weight_scale: quarter\nbase_voxel_w: 128\nmatch_w_min: 64\nmax_rmse: 0.2\n");
    const auto r = normalizeLayer(n);
    EXPECT_EQ(r.rejected.size(), 2u);
    EXPECT_TRUE(contains(r.rejected, "base_voxel_w"));
    EXPECT_TRUE(contains(r.rejected, "match_w_min"));
    EXPECT_TRUE(contains(r.rejected, "weight_scale"));
    EXPECT_FALSE(n["base_voxel_w"]);                           // 不按数值大小猜单位
    EXPECT_FALSE(n["match_w_min"]);
    EXPECT_FALSE(n["weight_scale"]);
    EXPECT_DOUBLE_EQ(wOf(n, "max_rmse"), 0.2);

    // 单位未知但这一层没有 W 键：仍然要报出来
    YAML::Node bare = YAML::Load("weight_scale: quarter\nradius: 60\n");
    const auto rb = normalizeLayer(bare);
    ASSERT_EQ(rb.rejected.size(), 1u);
    EXPECT_TRUE(contains(rb.rejected, "weight_scale"));
    EXPECT_FALSE(bare["weight_scale"]);
    EXPECT_DOUBLE_EQ(wOf(bare, "radius"), 60.0);
}

TEST(MapWeightConfig, SubTickGainIsRejectedAndOffTickGainIsReported) {
    YAML::Node tiny = YAML::Load("weight_scale: unit\npersistency_hit_gain: 0.001\n");
    const auto r1 = normalizeLayer(tiny);
    ASSERT_EQ(r1.rejected.size(), 1u);                         // 不足半格：每一票都会取整成 0
    EXPECT_FALSE(tiny["persistency_hit_gain"]);

    YAML::Node off = YAML::Load("weight_scale: unit\npersistency_hit_gain: 0.005\n");
    const auto r2 = normalizeLayer(off);
    EXPECT_TRUE(r2.rejected.empty());
    ASSERT_EQ(r2.notices.size(), 1u);                          // 不是整格：照常生效，提示实际格数
    EXPECT_TRUE(contains(r2.notices, "1/255"));
    EXPECT_DOUBLE_EQ(wOf(off, "persistency_hit_gain"), 0.005);
}

TEST(MapWeightConfig, NonWeightKeysAreUntouchedAndCallIsIdempotent) {
    YAML::Node n = YAML::Load(
        "persistency_hit_gain: 8\nmatch_w_min: 0\nmax_rmse: 0.2\nwrite_min_fitness: 0.6\nradius: 60\n");
    const auto r = normalizeLayer(n);
    EXPECT_TRUE(r.rejected.empty());
    EXPECT_TRUE(r.notices.empty());
    EXPECT_DOUBLE_EQ(wOf(n, "match_w_min"), 0.0);              // 零是合法值：关闭新点的附加门
    EXPECT_DOUBLE_EQ(wOf(n, "max_rmse"), 0.2);
    EXPECT_DOUBLE_EQ(wOf(n, "write_min_fitness"), 0.6);
    EXPECT_DOUBLE_EQ(wOf(n, "radius"), 60.0);

    YAML::Emitter e1;
    e1 << n;
    const std::string once = e1.c_str();
    const auto again = normalizeLayer(n);
    EXPECT_TRUE(again.rejected.empty());
    EXPECT_TRUE(again.notices.empty());
    YAML::Emitter e2;
    e2 << n;
    EXPECT_EQ(e2.c_str(), once);                               // 第二次调用不产生任何变化
}

TEST(MapWeightConfig, MissingWeightKeysLeaveTheNodeAlone) {
    YAML::Node n = YAML::Load("radius: 60\n");
    const auto r = normalizeLayer(n);
    EXPECT_TRUE(r.rejected.empty());
    EXPECT_TRUE(r.notices.empty());
    EXPECT_DOUBLE_EQ(wOf(n, "radius"), 60.0);
    EXPECT_EQ(n["weight_scale"].as<std::string>(), "unit");
    for (const auto& it : n) EXPECT_NE(it.first.as<std::string>(), "base_voxel_w");   // 不顺手创建空键
}

// 显式写 legacy255 与不写等价 (评审补): 仿真配置里的 1 仍是 1/255, 满票正好一格, 不提示。
TEST(MapWeightConfig, ExplicitLegacyScaleIsConvertedOnce) {
    YAML::Node n = YAML::Load(
        "weight_scale: legacy255\npersistency_hit_gain: 1\npersistency_anchor: 1\nmatch_w_min: 128\n");
    const auto r = normalizeLayer(n);
    EXPECT_TRUE(r.rejected.empty());
    EXPECT_TRUE(r.notices.empty());
    EXPECT_NEAR(wOf(n, "persistency_hit_gain"), 1.0 / 255.0, 1e-12);
    EXPECT_NEAR(wOf(n, "persistency_anchor"), 1.0 / 255.0, 1e-12);
    EXPECT_NEAR(wOf(n, "match_w_min"), 128.0 / 255.0, 1e-12);
    EXPECT_EQ(n["weight_scale"].as<std::string>(), "unit");
}

// 按旧刻度换算后不足一格 (很可能是照着新模板写了 0~1 的值、却没写 weight_scale: unit):
// 换算不变, 但要提示。只提示、不拒绝, 不按数值大小猜单位。
TEST(MapWeightConfig, LegacyLayerValueBelowOneTickGetsANotice) {
    YAML::Node m = YAML::Load("match_w_min: 0.376\nbase_voxel_w: 128\n");
    const auto r = normalizeLayer(m);
    EXPECT_TRUE(r.rejected.empty());
    ASSERT_EQ(r.notices.size(), 1u);
    EXPECT_TRUE(contains(r.notices, "match_w_min"));
    EXPECT_TRUE(contains(r.notices, "weight_scale: unit"));
    EXPECT_NEAR(wOf(m, "match_w_min"), 0.376 / 255.0, 1e-12);     // 换算本身不变
    EXPECT_NEAR(wOf(m, "base_voxel_w"), 128.0 / 255.0, 1e-12);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
