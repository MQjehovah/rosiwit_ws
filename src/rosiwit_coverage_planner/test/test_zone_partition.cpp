// zone_partition.hpp 的单元测试: 分区 / 门洞断开 / 小碎块合并
#include <cmath>
#include <vector>

#include <opencv2/opencv.hpp>
#include <gtest/gtest.h>

#include "coverage_planner/zone_partition.hpp"

using namespace coverage_planner;

namespace {

cv::Mat rectMask(int w, int h, int x0, int y0, int x1, int y1) {
  cv::Mat m = cv::Mat::zeros(h, w, CV_8U);
  cv::rectangle(m, cv::Point(x0, y0), cv::Point(x1, y1), cv::Scalar(255), cv::FILLED);
  return m;
}

}  // namespace

TEST(ZonePartition, SingleRectangle) {
  const int W = 120, H = 100;
  cv::Mat reach = rectMask(W, H, 10, 10, W - 11, H - 11);
  GridGeometry geom{0.05, 0.0, 0.0, H};
  ZonePartitioner p(geom);
  ZoneConfig cfg;
  cfg.split_radius = 0.30;
  auto zones = p.partition(reach, cfg);
  ASSERT_EQ(zones.size(), 1u);
  EXPECT_EQ(zones[0].id, 0);
  EXPECT_NEAR(zones[0].area, cv::countNonZero(reach) * 0.0025, 1e-6);
  EXPECT_EQ(zones[0].x0, 10);
  EXPECT_EQ(zones[0].y0, 10);
  EXPECT_TRUE(zones[0].neighbors.empty());
  EXPECT_GT(zones[0].centroid.x, 0.0);
}

TEST(ZonePartition, NarrowDoorwaySplitsZones) {
  const int W = 140, H = 80;
  cv::Mat reach = cv::Mat::zeros(H, W, CV_8U);
  cv::rectangle(reach, cv::Point(10, 20), cv::Point(70, 60), cv::Scalar(255), cv::FILLED);
  cv::rectangle(reach, cv::Point(90, 20), cv::Point(130, 60), cv::Scalar(255), cv::FILLED);
  // 0.7m 门洞 (14 格): 小于 2*(0.31+0.30)=1.22m, 应被切成两个分区
  cv::rectangle(reach, cv::Point(70, 38), cv::Point(90, 42), cv::Scalar(255), cv::FILLED);

  GridGeometry geom{0.05, 0.0, 0.0, H};
  ZonePartitioner p(geom);
  ZoneConfig cfg;
  cfg.split_radius = 0.30;
  auto zones = p.partition(reach, cfg);
  ASSERT_EQ(zones.size(), 2u) << "narrow doorway should split zones";
  ASSERT_EQ(zones[0].neighbors.size(), 1u);
  EXPECT_EQ(zones[1].neighbors.size(), 1u);
  EXPECT_EQ(zones[0].neighbors[0], 1);
  EXPECT_EQ(zones[1].neighbors[0], 0);
}

TEST(ZonePartition, SmallBlobMergedIntoNeighbor) {
  const int W = 120, H = 100;
  cv::Mat reach = cv::Mat::zeros(H, W, CV_8U);
  // 主体 3m x 3m
  cv::rectangle(reach, cv::Point(10, 10), cv::Point(69, 69), cv::Scalar(255), cv::FILLED);
  // 0.4m 宽的窄颈 (腐蚀后断开)
  cv::rectangle(reach, cv::Point(69, 38), cv::Point(76, 41), cv::Scalar(255), cv::FILLED);
  // 1m2 的小块 (20x20 格)
  cv::rectangle(reach, cv::Point(77, 30), cv::Point(96, 49), cv::Scalar(255), cv::FILLED);
  GridGeometry geom{0.05, 0.0, 0.0, H};
  ZonePartitioner p(geom);
  ZoneConfig cfg;
  cfg.split_radius = 0.30;
  cfg.min_area = 2.0;
  auto zones = p.partition(reach, cfg);
  EXPECT_EQ(zones.size(), 1u) << "1m2 blob should be merged into the 9m2 body";
}
