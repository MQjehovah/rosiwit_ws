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

// ---- 整条多段路径的进度 (app 的 execution_index / execution_percent) ----

TEST(WholePathProgress, SpansSegmentsInsteadOfRestarting)
{
  std::vector<std::vector<core::Pose2D>> segs(2);
  for (double x = 0.0; x <= 3.0 + 1e-9; x += 0.05) { segs[0].push_back(P(x, 0)); }
  for (double x = 3.0; x <= 7.0 + 1e-9; x += 0.05) { segs[1].push_back(P(x, 0)); }
  const size_t n0 = segs[0].size();

  movebase::WholePathProgress pr;
  pr.setSegments(segs);
  ASSERT_TRUE(pr.active());
  EXPECT_NEAR(pr.totalLength(), 7.0, 0.02);

  pr.beginSegment(0, 0);
  pr.update(P(1.5, 0));
  EXPECT_NEAR(pr.percent(), 1.5 / 7.0, 0.01);
  EXPECT_NEAR(static_cast<double>(pr.globalIndex()), 1.5 / 0.05, 2.0);

  // 换段: 索引/百分比从"上一段末尾"接着走, 不是从 0 重来
  pr.beginSegment(1, 0);
  EXPECT_NEAR(pr.percent(), 3.0 / 7.0, 0.01);
  EXPECT_GE(pr.globalIndex(), n0 - 1);
  pr.update(P(5.0, 0));
  EXPECT_NEAR(pr.percent(), 5.0 / 7.0, 0.01);
  EXPECT_NEAR(static_cast<double>(pr.globalIndex()), static_cast<double>(n0) + 2.0 / 0.05, 3.0);

  pr.update(P(7.0, 0));
  EXPECT_NEAR(pr.percent(), 1.0, 1e-3);
}

TEST(WholePathProgress, HoldsWhenFarFromPathAndResumesAfter)
{
  std::vector<std::vector<core::Pose2D>> segs(1);
  for (double x = 0.0; x <= 6.0 + 1e-9; x += 0.05) { segs[0].push_back(P(x, 0)); }
  movebase::WholePathProgress pr;
  pr.setSegments(segs);
  pr.beginSegment(0, 0);
  pr.update(P(1.0, 0));
  const size_t idx = pr.globalIndex();
  const double pct = pr.percent();
  ASSERT_NEAR(pct, 1.0 / 6.0, 0.02);

  // 绕行/段间连接: 离原始路径 1.5m, 进度保持
  pr.update(P(1.0, 1.5));
  EXPECT_EQ(pr.globalIndex(), idx);
  EXPECT_NEAR(pr.percent(), pct, 1e-9);

  // 绕行 3m 后回到路径: 索引跟上车, 并且是向前跳
  pr.update(P(4.0, 0));
  EXPECT_GT(pr.globalIndex(), idx + 20);
  EXPECT_NEAR(pr.percent(), 4.0 / 6.0, 0.02);
}

TEST(WholePathProgress, ClosedLoopDoesNotJumpToEndAtStart)
{
  // 闭合回路: 终点离起点 0.1m. 起步时不能直接显示 100%.
  std::vector<std::vector<core::Pose2D>> segs(1);
  auto add = [&](double x0, double y0, double x1, double y1) {
    const double len = std::hypot(x1 - x0, y1 - y0);
    const int n = std::max(1, static_cast<int>(len / 0.05));
    for (int i = 0; i < n; ++i) {
      const double t = static_cast<double>(i) / n;
      segs[0].push_back(P(x0 + t * (x1 - x0), y0 + t * (y1 - y0)));
    }
  };
  add(0, 0, 4, 0);
  add(4, 0, 4, 2);
  add(4, 2, 0, 2);
  add(0, 2, 0, 0.1);

  movebase::WholePathProgress pr;
  pr.setSegments(segs);
  pr.beginSegment(0, 0);
  pr.update(P(0.0, 0.0));
  EXPECT_LT(pr.percent(), 0.05);

  double prev = pr.percent();
  pr.update(P(2.0, 0));
  EXPECT_GT(pr.percent(), prev);
  prev = pr.percent();
  pr.update(P(4.0, 1.0));
  EXPECT_GT(pr.percent(), prev);
  prev = pr.percent();
  pr.update(P(0.0, 1.0));
  EXPECT_GT(pr.percent(), prev);
  pr.update(P(0.0, 0.1));
  EXPECT_NEAR(pr.percent(), 1.0, 0.02);
}

TEST(WholePathProgress, PathIndexSliceStartsAtOffset)
{
  // goal 带 path_index: 从段内第 20 个点开始执行, 开始时的进度就是那一点.
  std::vector<std::vector<core::Pose2D>> segs(1);
  for (double x = 0.0; x <= 4.0 + 1e-9; x += 0.05) { segs[0].push_back(P(x, 0)); }
  movebase::WholePathProgress pr;
  pr.setSegments(segs);
  pr.beginSegment(0, 20);
  EXPECT_GE(pr.globalIndex(), 20u);
  EXPECT_NEAR(pr.percent(), 1.0 / 4.0, 0.02);
  pr.update(P(1.0 + 0.05 * 20, 0));
  EXPECT_GE(pr.globalIndex(), 20u);
}
