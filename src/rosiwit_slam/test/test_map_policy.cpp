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
    c.write_min_fitness = 0.60;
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

// 写图覆盖率下限: 开图态用 write_min_fitness (与 lost_fitness 解耦), 桥接态用子图门槛
TEST(MapPolicy, WriteBarDependsOnBridging)
{
    MapPolicy p; p.c = baseCfg();
    EXPECT_DOUBLE_EQ(p.writeBar(false), 0.60);
    EXPECT_DOUBLE_EQ(p.writeBar(true), 0.35);
    // 解耦: 调丢定位阈值不影响写图门槛
    p.c.lost_fitness = 0.45;
    EXPECT_DOUBLE_EQ(p.writeBar(false), 0.60);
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

// 写图门是纯组合器: 4 组输入, 任一不过就不写; 覆盖率只有一个下限
TEST(MapPolicy, CanWriteFrameCombinesGroups)
{
    MapPolicy p; p.c = baseCfg();
    EXPECT_TRUE(p.canWriteFrame(true, true, true, 0.90));
    EXPECT_FALSE(p.canWriteFrame(false, true, true, 0.90)) << "模式不允许";
    EXPECT_FALSE(p.canWriteFrame(true, false, true, 0.90)) << "质量门控不过";
    EXPECT_FALSE(p.canWriteFrame(true, true, false, 0.90)) << "锚证据不足";
    EXPECT_FALSE(p.canWriteFrame(true, true, true, 0.59)) << "低于唯一覆盖率下限";
    EXPECT_TRUE(p.canWriteFrame(true, true, true, 0.60)) << "等于下限放行";
    // 覆盖率下限与 lost_fitness 解耦
    p.c.lost_fitness = 0.40;
    EXPECT_FALSE(p.canWriteFrame(true, true, true, 0.59));
}

// 大变化区的新写门 (2026-12-27, P4; 任务书 5.2): 独立分支, 四项缺一不可; 不看联合目标的覆盖率。
TEST(MapPolicy, CanWriteVerifiedFrameNeedsAllFour)
{
    MapPolicy p; p.c = baseCfg();
    EXPECT_TRUE(p.canWriteVerifiedFrame(true, true, true, true));
    EXPECT_FALSE(p.canWriteVerifiedFrame(false, true, true, true)) << "禁写条件触发";
    EXPECT_FALSE(p.canWriteVerifiedFrame(true, false, true, true)) << "独立验证没通过";
    EXPECT_FALSE(p.canWriteVerifiedFrame(true, true, false, true)) << "误差预算超限";
    EXPECT_FALSE(p.canWriteVerifiedFrame(true, true, true, false)) << "位姿不稳 / 没被接受";
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
