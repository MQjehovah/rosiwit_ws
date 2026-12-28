// ============================================================
// RGB-D 点云障碍过滤 / 时间确认
//
// ROS 无关模块: 输入一帧已转到 map 系的 RGB-D 点云 (以及传感器原点、
// 车体位姿), 完成距离/高度过滤、车体 footprint 排除、xy 体素格聚集,
// 按"连续 confirm_window 个处理周期里至少 confirm_hits 次命中"确认,
// 输出 map 系稀疏障碍点。导航侧按路相机各持有一个实例; 后续可整体
// 搬到感知节点复用。
// ============================================================
#ifndef ROSIWIT_NAVIGATION__NAV_CORE_RGBD_OBSTACLE_FILTER_HPP_
#define ROSIWIT_NAVIGATION__NAV_CORE_RGBD_OBSTACLE_FILTER_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <unordered_map>
#include <vector>

#include "rosiwit_navigation/nav_core/types.hpp"
#include "rosiwit_navigation/nav_core/voxel_layer.hpp"

namespace rosiwit_navigation
{
namespace core
{

struct RgbdObstacleConfig
{
  double min_range = 0.3;        // 距传感器原点 3D 距离下限 (m)
  double max_range = 3.0;        // 距传感器原点 3D 距离上限 (m)
  double min_height = 0.10;      // 相对车体基准高度下限 (map z - robot z)
  double max_height = 1.20;      // 相对车体基准高度上限
  double voxel_size = 0.05;      // xy 体素格边长 (m)
  int min_cell_points = 2;       // 单帧单格最少点数
  int confirm_hits = 2;          // 确认窗口内最少命中周期数
  int confirm_window = 3;        // 连续处理周期窗口
  double self_margin = 0.05;     // 车体 footprint 外扩 (m)
  Footprint footprint;           // base 系多边形; 空 = 不做车体排除
  size_t max_points = 2000;      // 输出点数上限 (离车体最近优先)
};

struct RgbdRobotPose
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
};

class RgbdObstacleFilter
{
public:
  explicit RgbdObstacleFilter(const RgbdObstacleConfig & config = RgbdObstacleConfig());

  void setConfig(const RgbdObstacleConfig & config);
  const RgbdObstacleConfig & config() const { return config_; }
  void reset();

  /// 输入一帧 map 系点云 / 传感器原点 / 车体位姿; 每次调用算一个处理周期.
  std::vector<Point3D> process(const std::vector<Point3D> & map_points,
                               const Point3D & sensor_origin,
                               const RgbdRobotPose & robot_pose);

private:
  struct Cell
  {
    int ix = 0;
    int iy = 0;
    double z = 0.0;
    std::deque<uint64_t> hits;
  };
  struct FrameHit
  {
    int ix = 0;
    int iy = 0;
    int count = 0;
    double z_sum = 0.0;
  };

  static int64_t keyOf(int ix, int iy);
  bool insideExpandedFootprint(double local_x, double local_y) const;
  static double distanceToPolygon(double x, double y, const Footprint & polygon);

  RgbdObstacleConfig config_;
  std::unordered_map<int64_t, Cell> cells_;
  uint64_t cycle_ = 0;
};

}  // namespace core
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION__NAV_CORE_RGBD_OBSTACLE_FILTER_HPP_
