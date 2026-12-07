// zone_coverage_planner.hpp 的单元测试: 单区弓字 / 多区排序与连接
#include <cmath>
#include <vector>

#include <opencv2/opencv.hpp>
#include <gtest/gtest.h>

#include "coverage_planner/zone_coverage_planner.hpp"
#include "coverage_planner/zone_partition.hpp"

using namespace coverage_planner;

namespace {

constexpr double kRes = 0.05;

cv::Mat rectMask(int w, int h, int x0, int y0, int x1, int y1) {
  cv::Mat m = cv::Mat::zeros(h, w, CV_8U);
  cv::rectangle(m, cv::Point(x0, y0), cv::Point(x1, y1), cv::Scalar(255), cv::FILLED);
  return m;
}

double bandCoverage(const cv::Mat & reach, const std::vector<Pose2D> & poses,
                    const GridGeometry & geom, double sweep) {
  long total = 0, covered = 0;
  const double r2 = (0.5 * sweep) * (0.5 * sweep);
  for (int y = 0; y < reach.rows; ++y) {
    for (int x = 0; x < reach.cols; ++x) {
      if (!reach.at<uchar>(y, x)) continue;
      ++total;
      const Vec2 w = geom.cellToWorld(x, y);
      bool ok = false;
      for (const auto & p : poses) {
        const double dx = p.x - w.x;
        const double dy = p.y - w.y;
        if (dx * dx + dy * dy <= r2) { ok = true; break; }
      }
      if (ok) ++covered;
    }
  }
  return total > 0 ? static_cast<double>(covered) / total : 0.0;
}

double pathLength(const std::vector<Pose2D> & poses) {
  double s = 0.0;
  for (size_t i = 1; i < poses.size(); ++i) {
    s += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
  }
  return s;
}

}  // namespace

TEST(ZoneCoveragePlanner, RectangleLongLanesAndFullCoverage) {
  const int W = 120, H = 100;
  cv::Mat reach = rectMask(W, H, 7, 7, W - 8, H - 8);
  GridGeometry geom{kRes, 0.0, 0.0, H};
  ZonePartitioner partitioner(geom);
  ZoneConfig zcfg;
  zcfg.split_radius = 0.30;
  auto zones = partitioner.partition(reach, zcfg);
  ASSERT_EQ(zones.size(), 1u);

  ZoneCoveragePlanner planner(geom);
  ZonePlanConfig pcfg;
  pcfg.sweep_width = 0.5;
  ZonePath zp = planner.planZone(zones[0], pcfg, Vec2{0.0, 0.0});
  ASSERT_TRUE(zp.valid);
  EXPECT_GT(zp.stats.lanes, 5);
  // 面积/扫宽 ≈ 45.6m; 10 条 lane + 掉头移动 ≈ 58m
  EXPECT_LT(pathLength(zp.poses), 70.0);
  EXPECT_GT(bandCoverage(reach, zp.poses, geom, 0.5), 0.97);
}

TEST(ZoneCoveragePlanner, TwoZonesOrderedAndConnected) {
  const int W = 160, H = 80;
  cv::Mat reach = cv::Mat::zeros(H, W, CV_8U);
  cv::rectangle(reach, cv::Point(10, 20), cv::Point(70, 60), cv::Scalar(255), cv::FILLED);
  cv::rectangle(reach, cv::Point(90, 20), cv::Point(150, 60), cv::Scalar(255), cv::FILLED);
  cv::rectangle(reach, cv::Point(70, 38), cv::Point(90, 42), cv::Scalar(255), cv::FILLED);

  GridGeometry geom{kRes, 0.0, 0.0, H};
  ZonePartitioner partitioner(geom);
  ZoneConfig zcfg;
  zcfg.split_radius = 0.30;
  auto zones = partitioner.partition(reach, zcfg);
  ASSERT_EQ(zones.size(), 2u);

  ZoneCoveragePlanner planner(geom);
  ZonePlanConfig pcfg;
  pcfg.sweep_width = 0.5;
  ZonePlanResult r = planner.planZones(zones, reach, pcfg);
  ASSERT_FALSE(r.poses.empty());
  EXPECT_EQ(r.order.size(), 2u);
  EXPECT_EQ(r.zones.size(), 2u);
  EXPECT_GT(r.stats.lanes, 8);
  // 两区之间要经过门洞连接, 路径应包含门洞附近的点
  bool near_door = false;
  for (const auto & p : r.poses) {
    if (std::fabs(p.x - 4.0) < 0.8 && std::fabs(p.y - 2.0) < 0.8) near_door = true;
  }
  EXPECT_TRUE(near_door) << "path should pass the doorway (x≈4.0, y≈2.0)";
}
