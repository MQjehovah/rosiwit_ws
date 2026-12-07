// ============================================================================
// test_cbf_safety_filter.cpp — CbfSafetyFilter 单元测试
//
// 覆盖:
//   * 正前方 lethal 障碍: v 单调下降、每拍受加速度限幅、最终停住、ω 不抖;
//   * 侧后方障碍: 不改变原来的巡航指令;
//   * 空旷: 输出收敛到 desired;
//   * 无可行解: 回退到最大减速, v 不增、ω 有界.
// ============================================================================
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "rosiwit_navigation/nav_core/cbf_safety_filter.hpp"

namespace
{

using rosiwit_navigation::core::CbfConfig;
using rosiwit_navigation::core::CbfSafetyFilter;
using rosiwit_navigation::core::CostmapGrid;
using rosiwit_navigation::core::Obstacle;
using rosiwit_navigation::core::ObstacleArray;
using rosiwit_navigation::core::Pose2D;
using rosiwit_navigation::core::VelocityCommand;

constexpr double kCtrlDt = 0.1;

CbfConfig MakeConfig()
{
  CbfConfig cfg;
  cfg.max_v = 0.6;
  cfg.max_w = 1.0;
  cfg.max_accel = 0.5;
  cfg.max_angular_accel = 1.0;
  cfg.min_dist = 0.10;
  cfg.horizon = 0.8;
  cfg.dt = kCtrlDt;
  cfg.brake_decel = 0.5;
  // 0.4m x 0.3m 车体, 与实车量级一致.
  cfg.footprint = {{-0.2, -0.15}, {0.2, -0.15}, {0.2, 0.15}, {-0.2, 0.15}};
  cfg.footprint_spacing = 0.08;
  return cfg;
}

CostmapGrid MakeCostmap(double half_size = 5.0, double resolution = 0.05)
{
  CostmapGrid grid;
  const int cells = static_cast<int>(std::lround(2.0 * half_size / resolution));
  grid.info.width = static_cast<unsigned int>(cells);
  grid.info.height = static_cast<unsigned int>(cells);
  grid.info.resolution = resolution;
  grid.info.origin.position.x = -half_size;
  grid.info.origin.position.y = -half_size;
  grid.data.assign(static_cast<size_t>(cells) * static_cast<size_t>(cells), 0);
  return grid;
}

void FillBox(CostmapGrid & grid, double x0, double x1, double y0, double y1,
             int8_t value = 100)
{
  const auto & info = grid.info;
  int mx0 = static_cast<int>(std::floor((x0 - info.origin.position.x) / info.resolution));
  int mx1 = static_cast<int>(std::floor((x1 - info.origin.position.x) / info.resolution));
  int my0 = static_cast<int>(std::floor((y0 - info.origin.position.y) / info.resolution));
  int my1 = static_cast<int>(std::floor((y1 - info.origin.position.y) / info.resolution));
  mx0 = std::max(0, std::min(static_cast<int>(info.width) - 1, mx0));
  mx1 = std::max(0, std::min(static_cast<int>(info.width) - 1, mx1));
  my0 = std::max(0, std::min(static_cast<int>(info.height) - 1, my0));
  my1 = std::max(0, std::min(static_cast<int>(info.height) - 1, my1));
  for (int y = my0; y <= my1; ++y) {
    for (int x = mx0; x <= mx1; ++x) {
      grid.data[static_cast<size_t>(y) * info.width + static_cast<size_t>(x)] = value;
    }
  }
}

/// 在空旷地图上把滤波器拉到 (desired_v, desired_w) 的稳态.
void RampToSteady(CbfSafetyFilter & filter, const Pose2D & pose,
                  const CostmapGrid & costmap, double desired_v, double desired_w,
                  int steps = 30)
{
  for (int i = 0; i < steps; ++i) {
    (void)filter.filter(pose, VelocityCommand(desired_v, 0.0, desired_w),
                        costmap, ObstacleArray(), kCtrlDt);
  }
}

}  // namespace

TEST(CbfSafetyFilter, EmptyMapTracksDesired)
{
  CbfSafetyFilter filter;
  ASSERT_TRUE(filter.initialize(MakeConfig()));

  const CostmapGrid costmap = MakeCostmap();
  const Pose2D pose(0.0, 0.0, 0.0);
  RampToSteady(filter, pose, costmap, 0.4, 0.2);

  const VelocityCommand out =
    filter.filter(pose, VelocityCommand(0.4, 0.0, 0.2), costmap,
                  ObstacleArray(), kCtrlDt);
  EXPECT_NEAR(out.linear_x, 0.4, 1e-6);
  EXPECT_NEAR(out.angular_z, 0.2, 1e-6);
  EXPECT_NEAR(out.lateral_y, 0.0, 1e-12);
  EXPECT_FALSE(filter.fallbackActive());
}

TEST(CbfSafetyFilter, AccelLimitedFromRest)
{
  CbfSafetyFilter filter;
  const CbfConfig cfg = MakeConfig();
  ASSERT_TRUE(filter.initialize(cfg));

  const CostmapGrid costmap = MakeCostmap();
  const VelocityCommand out =
    filter.filter(Pose2D(0.0, 0.0, 0.0), VelocityCommand(0.5, 0.0, 0.8),
                  costmap, ObstacleArray(), kCtrlDt);
  EXPECT_LE(out.linear_x, cfg.max_accel * kCtrlDt + 1e-9);
  EXPECT_LE(std::fabs(out.angular_z), cfg.max_angular_accel * kCtrlDt + 1e-9);
}

TEST(CbfSafetyFilter, FrontObstacleDeceleratesSmoothlyToZero)
{
  CbfSafetyFilter filter;
  const CbfConfig cfg = MakeConfig();
  ASSERT_TRUE(filter.initialize(cfg));

  Pose2D pose(0.0, 0.0, 0.0);
  const CostmapGrid clear = MakeCostmap();
  RampToSteady(filter, pose, clear, 0.4, 0.0);
  ASSERT_NEAR(filter.lastCommand().linear_x, 0.4, 1e-6);

  // 正前方 1.2m 处一堵墙 (留出制动距离).
  CostmapGrid blocked = MakeCostmap();
  FillBox(blocked, 1.2, 4.0, -1.0, 1.0);

  double prev_v = filter.lastCommand().linear_x;
  bool stopped = false;
  int intermediate_steps = 0;
  for (int i = 0; i < 200; ++i) {
    const VelocityCommand out =
      filter.filter(pose, VelocityCommand(0.4, 0.0, 0.0), blocked,
                    ObstacleArray(), kCtrlDt);

    // 不瞬跳: 每拍速度变化不超过加速度限幅.
    EXPECT_LE(std::fabs(out.linear_x - prev_v), cfg.max_accel * kCtrlDt + 1e-9)
      << "step " << i;
    // 接近障碍时只允许减速.
    EXPECT_LE(out.linear_x, prev_v + 1e-9) << "step " << i;
    // ω 不抖 (desired=0, 障碍正对).
    EXPECT_LE(std::fabs(out.angular_z), 1e-6) << "step " << i;

    if (out.linear_x > 0.01 && out.linear_x < 0.39) { ++intermediate_steps; }
    prev_v = out.linear_x;

    // 用输出积分位姿, 模拟真实闭环.
    pose.x += out.linear_x * kCtrlDt;
    pose.theta += out.angular_z * kCtrlDt;

    if (out.linear_x < 0.005 && pose.x > 0.3) {
      stopped = true;
      break;
    }
  }

  EXPECT_TRUE(stopped);
  EXPECT_GT(intermediate_steps, 2);       // 确实是逐拍减速, 不是一步归零
  EXPECT_GT(pose.x, 0.3);                 // 已经朝障碍前进
  EXPECT_LT(pose.x + 0.2, 1.2);           // 车头没有越过墙面
}

TEST(CbfSafetyFilter, SideRearObstacleKeepsCruiseSpeed)
{
  CbfSafetyFilter filter;
  ASSERT_TRUE(filter.initialize(MakeConfig()));

  const CostmapGrid costmap = MakeCostmap();
  const Pose2D pose(0.0, 0.0, 0.0);
  RampToSteady(filter, pose, costmap, 0.4, 0.0);

  // 侧后方一个圆障碍: 不在前进走廊里.
  ObstacleArray obstacles;
  obstacles.push_back(Obstacle{-0.5, 0.5, 0.2});

  const VelocityCommand out =
    filter.filter(pose, VelocityCommand(0.4, 0.0, 0.0), costmap,
                  obstacles, kCtrlDt);
  EXPECT_NEAR(out.linear_x, 0.4, 1e-6);
  EXPECT_NEAR(out.angular_z, 0.0, 1e-9);
  EXPECT_FALSE(filter.fallbackActive());
}

TEST(CbfSafetyFilter, NoFeasibleCandidateFallsBackToMaxDecel)
{
  CbfSafetyFilter filter;
  const CbfConfig cfg = MakeConfig();
  ASSERT_TRUE(filter.initialize(cfg));

  const CostmapGrid clear = MakeCostmap();
  const Pose2D pose(0.0, 0.0, 0.0);
  RampToSteady(filter, pose, clear, 0.4, 0.5);
  ASSERT_NEAR(filter.lastCommand().linear_x, 0.4, 1e-6);
  ASSERT_NEAR(filter.lastCommand().angular_z, 0.5, 1e-6);

  // 全图 lethal: 任何候选轨迹都不可行.
  CostmapGrid blocked = MakeCostmap();
  std::fill(blocked.data.begin(), blocked.data.end(), static_cast<int8_t>(100));

  double prev_v = filter.lastCommand().linear_x;
  double prev_w = filter.lastCommand().angular_z;
  VelocityCommand out;
  for (int i = 0; i < 12; ++i) {
    out = filter.filter(pose, VelocityCommand(0.4, 0.0, 0.5), blocked,
                        ObstacleArray(), kCtrlDt);
    EXPECT_LE(out.linear_x, prev_v + 1e-9) << "step " << i;
    EXPECT_GE(out.linear_x, 0.0) << "step " << i;
    EXPECT_LE(std::fabs(out.angular_z), cfg.max_w + 1e-9) << "step " << i;
    EXPECT_LE(std::fabs(out.angular_z - prev_w),
              cfg.max_angular_accel * kCtrlDt + 1e-9) << "step " << i;

    prev_v = out.linear_x;
    prev_w = out.angular_z;
  }

  EXPECT_TRUE(filter.fallbackActive());
  EXPECT_NEAR(out.linear_x, 0.0, 1e-9);   // 12 拍足够从 0.4 减到 0
  EXPECT_NEAR(out.angular_z, 0.0, 1e-9);  // 12 拍足够从 0.5 减到 0
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
