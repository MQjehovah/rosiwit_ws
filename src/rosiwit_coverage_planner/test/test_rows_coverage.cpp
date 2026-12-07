// rows_coverage.hpp 的单元测试: 房间分割 + 整房间弓字
#include <cmath>
#include <vector>

#include <opencv2/opencv.hpp>
#include <gtest/gtest.h>

#include "rows_coverage.hpp"

namespace {

constexpr double kRes = 0.05;

cv::Mat rectMask(int w, int h, int x0, int y0, int x1, int y1) {
  cv::Mat m = cv::Mat::zeros(h, w, CV_8U);
  cv::rectangle(m, cv::Point(x0, y0), cv::Point(x1, y1), cv::Scalar(255), cv::FILLED);
  return m;
}

double bandCoverage(const cv::Mat & reach, const std::vector<coverage_planner::Pose2D> & poses,
                    double sweep, double res) {
  long total = 0, covered = 0;
  const double r2 = (0.5 * sweep) * (0.5 * sweep);
  for (int y = 0; y < reach.rows; ++y) {
    for (int x = 0; x < reach.cols; ++x) {
      if (!reach.at<uchar>(y, x)) continue;
      ++total;
      const double px = (x + 0.5) * res;
      const double py = (reach.rows - 1 - y + 0.5) * res;
      bool ok = false;
      for (const auto & p : poses) {
        const double dx = p.x - px;
        const double dy = p.y - py;
        if (dx * dx + dy * dy <= r2) { ok = true; break; }
      }
      if (ok) ++covered;
    }
  }
  return total > 0 ? static_cast<double>(covered) / total : 0.0;
}

}  // namespace

TEST(RowsCoverage, RectangleLongLanesAndFullCoverage) {
  const int W = 120, H = 100;  // 6m x 5m
  // 车心可达区: 离墙 0.31m (6 格)
  cv::Mat reach = rectMask(W, H, 7, 7, W - 8, H - 8);
  mapcov_rows::RowStats stats;
  int rooms = 0;
  auto poses = mapcov_rows::planRoomsRows(reach, 0.5, kRes, H, 0.0, 0.0, 0.30, &stats, &rooms);
  ASSERT_FALSE(poses.empty());
  EXPECT_EQ(rooms, 1);
  EXPECT_GT(stats.lanes, 5) << "should use multiple long lanes";
  // 面积/扫宽 ≈ 45.6m; 10 条 lane + 掉头移动 ≈ 58m, 允许 70m
  const double len = [&] {
    double s = 0;
    for (size_t i = 1; i < poses.size(); ++i) {
      s += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
    }
    return s;
  }();
  EXPECT_LT(len, 70.0) << "path too long for the test rectangle";
  const double cov = bandCoverage(reach, poses, 0.5, kRes);
  EXPECT_GT(cov, 0.97) << "coverage=" << cov;
}

TEST(RowsCoverage, DoorwaySplitsIntoTwoRooms) {
  const int W = 140, H = 80;
  cv::Mat reach = cv::Mat::zeros(H, W, CV_8U);
  // 左房间 3m x 3m
  cv::rectangle(reach, cv::Point(10, 20), cv::Point(70, 60), cv::Scalar(255), cv::FILLED);
  // 右房间 3m x 3m
  cv::rectangle(reach, cv::Point(90, 20), cv::Point(130, 60), cv::Scalar(255), cv::FILLED);
  // 0.7m 宽门洞 (14 格): 门洞窄于 2*(0.31+0.30)=1.22m, 应被切开
  cv::rectangle(reach, cv::Point(70, 38), cv::Point(90, 42), cv::Scalar(255), cv::FILLED);
  auto rooms = mapcov_rows::segmentRooms(reach, 0.30, kRes);
  EXPECT_EQ(rooms.size(), 2u) << "narrow doorway should split rooms";

  mapcov_rows::RowStats stats;
  int roomCount = 0;
  auto poses = mapcov_rows::planRoomsRows(reach, 0.5, kRes, H, 0.0, 0.0, 0.30, &stats, &roomCount);
  ASSERT_FALSE(poses.empty());
  EXPECT_EQ(roomCount, 2);
  EXPECT_GT(stats.lanes, 8);
}
