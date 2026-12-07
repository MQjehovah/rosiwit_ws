// test_follow_path_sequence.cpp — navi_cmd=3 多段的纯逻辑: 段起始朝向 / 连接拼接
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "follow_path_sequence.h"
#include "rosiwit_navigation/nav_core/types.hpp"

using namespace rosiwit_navigation;

namespace {

core::Pose2D P(double x, double y, double theta = 0.0, double v = 1.0)
{
  core::Pose2D p;
  p.x = x;
  p.y = y;
  p.theta = theta;
  return p;
}

core::Path pathOf(const std::vector<core::Pose2D> & poses, double v)
{
  core::Path path;
  for (const auto & p : poses) {
    core::PathPoint pp;
    pp.pose = p;
    pp.velocity_x = v;
    path.points.push_back(pp);
  }
  return path;
}

}  // namespace

TEST(FollowPathSequence, SegmentStartYaw)
{
  EXPECT_NEAR(movebase::segmentStartYaw({P(0, 0), P(1, 0)}), 0.0, 1e-9);
  EXPECT_NEAR(movebase::segmentStartYaw({P(0, 0), P(0, 1)}), M_PI / 2, 1e-9);
  // 点不足: 用点自带 theta
  EXPECT_NEAR(movebase::segmentStartYaw({P(2, 3, 0.7)}), 0.7, 1e-9);
  EXPECT_NEAR(movebase::segmentStartYaw({}), 0.0, 1e-9);
}

TEST(FollowPathSequence, ComposeDedupsJointAndKeepsDirection)
{
  core::Path route = pathOf({P(0, 0), P(1, 0), P(2, 0)}, 1.0);
  route.points[1].velocity_x = -1.0;       // 连接段中间一点是倒车 (接头点会被去重)
  core::Path seg = pathOf({P(2.02, 0), P(3, 0), P(4, 0)}, 1.0);
  seg.points[1].velocity_x = -1.0;

  const core::Path out = movebase::composePathConnection(route, seg);
  // 接头 0.02m < 0.05m: 丢掉 route 末点
  ASSERT_EQ(out.points.size(), 5u);
  EXPECT_NEAR(out.points.back().pose.x, 4.0, 1e-9);
  // 方向逐点保留 (连接段倒车 / 新段倒车)
  EXPECT_LT(out.points[1].velocity_x, 0.0);
  EXPECT_LT(out.points[3].velocity_x, 0.0);
  EXPECT_GT(out.points[4].velocity_x, 0.0);
  // 接头处没有重复点
  for (size_t i = 1; i < out.points.size(); ++i) {
    const double d = std::hypot(out.points[i].pose.x - out.points[i - 1].pose.x,
                                out.points[i].pose.y - out.points[i - 1].pose.y);
    EXPECT_GT(d, 1e-6);
  }
}

TEST(FollowPathSequence, ComposeKeepsJointWhenFar)
{
  core::Path route = pathOf({P(0, 0), P(1, 0), P(2, 0)}, 1.0);
  core::Path seg = pathOf({P(2.5, 0), P(3, 0)}, 1.0);
  const core::Path out = movebase::composePathConnection(route, seg);
  EXPECT_EQ(out.points.size(), 5u);
  EXPECT_NEAR(out.points[2].pose.x, 2.0, 1e-9);
  EXPECT_NEAR(out.points[3].pose.x, 2.5, 1e-9);
}

TEST(FollowPathSequence, ComposeWithEmptyParts)
{
  core::Path route = pathOf({P(0, 0), P(1, 0)}, 1.0);
  const core::Path seg = pathOf({}, 1.0);
  EXPECT_EQ(movebase::composePathConnection(route, seg).points.size(), 2u);
  EXPECT_EQ(movebase::composePathConnection(core::Path(), route).points.size(), 2u);
  EXPECT_TRUE(movebase::composePathConnection(core::Path(), core::Path()).points.empty());
}
