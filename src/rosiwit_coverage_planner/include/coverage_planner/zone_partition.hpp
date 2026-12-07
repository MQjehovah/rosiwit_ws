// ============================================================================
// zone_partition.hpp — 全覆盖规划能力之一: 把可通行区划分成作业分区
//
// 输入: 车心可达区 mask (CV_8U, 255 = 可通行) + 栅格几何
// 输出: 若干 Zone (mask / 面积 / bbox / 质心 / 邻接关系)
//
// 做法:
//   1. 按门洞宽度腐蚀 -> 连通域作种子 (窄通道断开)
//   2. 多源 BFS 把每个可达格归属到最近的种子
//   3. 面积 < min_area 的碎块按邻接关系合并到相邻大分区
//   4. 过滤 < drop_area 的残余碎块
//
// 该模块只依赖 OpenCV core, 不依赖 ROS / 具体规划器.
// ============================================================================
#ifndef ROSIWIT_COVERAGE_PLANNER__ZONE_PARTITION_HPP_
#define ROSIWIT_COVERAGE_PLANNER__ZONE_PARTITION_HPP_

#include <cmath>
#include <vector>

#include <opencv2/core.hpp>

#include "coverage_planner/polygon_coverage_planner.hpp"

namespace coverage_planner {

/// 栅格几何: 图像坐标 (row 向下) <-> 世界坐标 (map 系, row 0 = 最高 y)
struct GridGeometry {
  double resolution = 0.05;
  double origin_x = 0.0;
  double origin_y = 0.0;
  int height = 0;  // 图像行数

  Vec2 cellToWorld(int cx, int cy) const {
    return Vec2{origin_x + (cx + 0.5) * resolution,
                origin_y + (height - 1 - cy + 0.5) * resolution};
  }
  cv::Point worldToCell(const Vec2 & p) const {
    return cv::Point(
      static_cast<int>(std::lround((p.x - origin_x) / resolution - 0.5)),
      height - 1 - static_cast<int>(std::lround((p.y - origin_y) / resolution - 0.5)));
  }
  int metersToCells(double m) const {
    return static_cast<int>(std::lround(m / resolution));
  }
};

struct ZoneConfig {
  double split_radius = 0.25;  // 门洞分割: 腐蚀半径 m (越大越容易切开)
  double min_area = 2.0;       // 小于该面积的块合并到相邻分区 m^2
  double drop_area = 1.0;      // 合并后仍小于该面积的块丢弃 m^2
};

/// 一个作业分区. mask 与原地图同尺寸, 255 = 该分区.
struct Zone {
  int id = -1;
  cv::Mat mask;
  double area = 0.0;          // m^2
  int x0 = 0, y0 = 0, x1 = -1, y1 = -1;  // bbox, 闭区间, 图像坐标
  Vec2 centroid{0.0, 0.0};    // 世界坐标
  std::vector<int> neighbors; // 相邻分区 id (4 邻接)
};

class ZonePartitioner {
public:
  explicit ZonePartitioner(const GridGeometry & geometry) : geom_(geometry) {}

  /// reachable: CV_8U, 非 0 = 可通行; 返回 id 连续 (0..N-1) 的分区.
  std::vector<Zone> partition(const cv::Mat & reachable, const ZoneConfig & config) const;

  /// 便捷函数: 自由空间按车体半宽腐蚀 -> 车心可达区.
  static cv::Mat makeReachable(const cv::Mat & free_mask, double half_width,
                               double resolution);

  const GridGeometry & geometry() const { return geom_; }

private:
  GridGeometry geom_;
};

}  // namespace coverage_planner

#endif  // ROSIWIT_COVERAGE_PLANNER__ZONE_PARTITION_HPP_
