// 切图规则 (src/interface/map_switch_rules.h, 2026-12-25 E03) 的单测.
//
// 背景: 跨层切换 (A 层 -> B 层) 时, 应用层给的初始位姿可能无效 (四元数全零/坐标非有限). 旧实现此时
// 用"最近一次实际位姿"兜底 —— 那是 A 层的坐标, 被当成 B 层的初值, 还会被写进目标层的 2D 播种缓存:
// 两层原点/朝向不同时, 机器人一上来就"定位"在错误位置.
// 规则: 历史位姿只允许在**同一张图**上兜底; 跨层必须用目标层的有效初值.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "map_switch_rules.h"

using namespace rosiwit_slam_ros1::map_switch;

// 应用层没下发初始位姿时四元数通常是全零 (占位), 不是 base_link 的 (0,0,0).
TEST(MapSwitchRules, AppPoseZeroQuaternionIsUnusable) {
    EXPECT_FALSE(appInitPoseUsable(1.0, 2.0, 0.0));
    EXPECT_FALSE(appInitPoseUsable(1.0, 2.0, 0.3)) << "模长不足 0.5 视为未下发";
    EXPECT_TRUE(appInitPoseUsable(1.0, 2.0, 1.0));
    EXPECT_FALSE(appInitPoseUsable(std::nan(""), 2.0, 1.0));
    EXPECT_FALSE(appInitPoseUsable(1.0, std::numeric_limits<double>::infinity(), 1.0));
    EXPECT_FALSE(appInitPoseUsable(1.0, 2.0, std::numeric_limits<double>::quiet_NaN()));
}

// 最近一次定位位姿只能在同图 (重设初值) 时兜底; 跨层一律不允许, 无论它多新.
TEST(MapSwitchRules, LastPoseFallbackOnlyForSameMap) {
    EXPECT_FALSE(lastPoseFallbackAllowed(/*same_map=*/false, 5.0));
    EXPECT_TRUE(lastPoseFallbackAllowed(/*same_map=*/true, 5.0));
    EXPECT_FALSE(lastPoseFallbackAllowed(true, 130.0)) << "超过 120s 太旧";
    EXPECT_FALSE(lastPoseFallbackAllowed(true, -1.0)) << "从未定位过";
}

TEST(MapSwitchRules, SwitchSeedOnlyFromUsableAppPose) {
    EXPECT_FALSE(switchSeedUsable(false));
    EXPECT_TRUE(switchSeedUsable(true));
}

// 跨层切换: 只有应用层初值可用才向核心下发初始位姿. 否则不播种 —— 上一张图的位姿是另一个坐标系;
// "位置 + 单位四元数 (yaw=0)"的伪种子同样不对 (toCoreBodyPose 只有在四元数全零时才走地图默认分支);
// 让核心保持未初始化, 走冷启动全局重定位.
TEST(MapSwitchRules, FloorSwitchAppliesInitPoseOnlyWhenUsable) {
    EXPECT_FALSE(applyInitPoseOnFloorSwitch(false));
    EXPECT_TRUE(applyInitPoseOnFloorSwitch(true));
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
