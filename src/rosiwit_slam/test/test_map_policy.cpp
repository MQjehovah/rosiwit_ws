// test/test_map_policy.cpp
// 2026-12-01: 地图写入判据的唯一出处。这些用例钉的是"判据的语义", 不是数值:
// 以后调阈值只改配置, 判定本身不该变。
#include <gtest/gtest.h>

#include <string>

#include "slam_core/map_policy.h"

using namespace rosiwit_slam;

namespace {
MapPolicyCfg baseCfg()
{
    MapPolicyCfg c;
    c.credible_fitness = 0.85;
    c.degraded_fitness = 0.70;
    c.lost_fitness = 0.60;
    c.write_bar_bridging = 0.35;
    c.max_rmse = 0.06;
    c.pose_corr_m = 0.10;
    c.pose_corr_deg = 1.0;
    c.maintainer_shadow = false;
    c.corridor_block_write = true;
    c.session_map_enabled = true;
    c.settle_anchor_s = 30.0;
    return c;
}
}  // namespace

// 写图门槛随"是否桥接"切换: 开图态看底图支撑 (lost_fitness), 桥接态看子图门槛
TEST(MapPolicy, WriteBarDependsOnBridging)
{
    MapPolicy p; p.c = baseCfg();
    EXPECT_DOUBLE_EQ(p.writeBar(false), 0.60);
    EXPECT_DOUBLE_EQ(p.writeBar(true), 0.35);
}

// 可信跟踪: 必须 LOCALIZED 且达可信线, 两者缺一不可
TEST(MapPolicy, TrackingNeedsLocalizedAndCredible)
{
    MapPolicy p; p.c = baseCfg();
    EXPECT_TRUE(p.tracking(true, 0.90));
    EXPECT_TRUE(p.tracking(true, 0.85));
    EXPECT_FALSE(p.tracking(true, 0.84));
    EXPECT_FALSE(p.tracking(false, 0.99));
}

// 位姿稳定: 平移/旋转/残差任一超限都不稳; rmse<0 表示本帧无残差 (不计)
TEST(MapPolicy, PoseStabilityTripsOnAnyAxis)
{
    MapPolicy p; p.c = baseCfg();
    EXPECT_TRUE(p.poseStable(0.05, 0.5, 0.03));
    EXPECT_FALSE(p.poseStable(0.11, 0.5, 0.03));
    EXPECT_FALSE(p.poseStable(0.05, 1.5, 0.03));
    EXPECT_FALSE(p.poseStable(0.05, 0.5, 0.07));
    EXPECT_TRUE(p.poseStable(0.05, 0.5, -1.0)) << "无残差不应判不稳";

    MapPolicyCfg no_limit = baseCfg();
    no_limit.max_rmse = 0.0;
    MapPolicy q; q.c = no_limit;
    EXPECT_TRUE(q.poseStable(0.05, 0.5, 0.50)) << "max_rmse=0 表示不设限";
}

// 每帧写图门: 影子模式 / 外推帧 / 走廊 / 桥接态 都要真的挡住
TEST(MapPolicy, CanWriteFrameGates)
{
    MapPolicy p; p.c = baseCfg();
    // 正常: LOCALIZED + 0.90 + accepted + 稳 + 不走廊 + 未外推 + 非桥接
    EXPECT_TRUE(p.canWriteFrame(true, false, false, true, true, 0.90, 0.02, 0.2, 0.03, 0, false));

    EXPECT_FALSE(p.canWriteFrame(true, false, false, false, true, 0.90, 0.02, 0.2, 0.03, 0, false))
        << "未采纳的帧不能写";
    EXPECT_FALSE(p.canWriteFrame(true, false, false, true, true, 0.90, 0.02, 0.2, 0.03, 3, false))
        << "外推 (coast) 帧不能写";
    EXPECT_FALSE(p.canWriteFrame(true, false, false, true, true, 0.90, 0.02, 0.2, 0.03, 0, true))
        << "走廊内默认禁止写图";
    EXPECT_FALSE(p.canWriteFrame(true, false, false, true, true, 0.84, 0.02, 0.2, 0.03, 0, false))
        << "fitness 未达 credible 不能写全局图";
    EXPECT_FALSE(p.canWriteFrame(true, true, false, true, true, 0.99, 0.02, 0.2, 0.03, 0, false))
        << "桥接态不写全局图 (写子图关键帧)";
    EXPECT_FALSE(p.canWriteFrame(true, false, true, true, true, 0.99, 0.02, 0.2, 0.03, 0, false))
        << "还拿着桥接联合目标时不能写 (自证)";
    EXPECT_FALSE(p.canWriteFrame(true, false, false, true, true, 0.90, 0.20, 0.2, 0.03, 0, false))
        << "位姿不稳不能写";

    MapPolicyCfg shadow = baseCfg();
    shadow.maintainer_shadow = true;
    MapPolicy s; s.c = shadow;
    EXPECT_FALSE(s.canWriteFrame(true, false, false, true, true, 0.99, 0.0, 0.0, 0.0, 0, false))
        << "影子模式一票否决";
}

// 锚定判据: 有底图探测值时只认它; 没有时才退回"非桥接 + 联合 fitness"
TEST(MapPolicy, BaseAnchoredPrefersBackgroundProbe)
{
    MapPolicy p; p.c = baseCfg();
    EXPECT_TRUE(p.baseAnchored(true, true, true, 0.90, 0.40))
        << "底图探测 0.90 -> 锚定, 即使桥接态联合 fitness 很低";
    EXPECT_FALSE(p.baseAnchored(true, true, true, 0.80, 0.95))
        << "底图探测 0.80 < credible -> 未锚定";
    EXPECT_TRUE(p.baseAnchored(true, true, false, -1.0, 0.90))
        << "无探测值: 非桥接 + 联合 fitness 达线 -> 锚定";
    EXPECT_FALSE(p.baseAnchored(true, true, true, -1.0, 0.99))
        << "无探测值且桥接态: 联合 fitness 再高也不能当锚定";
    EXPECT_FALSE(p.baseAnchored(true, false, false, 0.99, 0.99)) << "走廊不可写时不结算";
}

// 结算: 锚定时长 + 至少 2 个关键帧 + 开关打开
TEST(MapPolicy, ShouldSettleAnchored)
{
    MapPolicy p; p.c = baseCfg();
    EXPECT_TRUE(p.shouldSettleAnchored(true, 30.0, 3));
    EXPECT_FALSE(p.shouldSettleAnchored(true, 29.9, 3)) << "还没到周期";
    EXPECT_FALSE(p.shouldSettleAnchored(true, 60.0, 1)) << "只有一帧时没有可结算的段";
    EXPECT_FALSE(p.shouldSettleAnchored(false, 60.0, 3)) << "未锚定不结算";

    MapPolicyCfg off = baseCfg();
    off.settle_anchor_s = 0.0;
    MapPolicy q; q.c = off;
    EXPECT_FALSE(q.shouldSettleAnchored(true, 999.0, 9)) << "0 = 关闭";
}

// 自检只抓"逻辑自相矛盾", 不抓数值偏好
TEST(MapPolicy, ValidateCatchesContradictions)
{
    MapPolicy ok; ok.c = baseCfg();
    EXPECT_TRUE(ok.validate().empty());

    MapPolicyCfg bad = baseCfg();
    bad.lost_fitness = 0.75;          // 与 degraded 交叉
    MapPolicy a; a.c = bad;
    EXPECT_FALSE(a.validate().empty());

    MapPolicyCfg bad2 = baseCfg();
    bad2.degraded_fitness = 0.90;     // 超过 credible
    MapPolicy b; b.c = bad2;
    EXPECT_FALSE(b.validate().empty());

    MapPolicyCfg bad3 = baseCfg();
    bad3.settle_anchor_s = 30.0;
    bad3.session_map_enabled = false;
    MapPolicy c3; c3.c = bad3;
    EXPECT_FALSE(c3.validate().empty()) << "开着结算却没有子图";
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
