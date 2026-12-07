// ============================================================================
// zone_coverage_planner.hpp — 全覆盖规划能力之二: 对分区做整区弓字规划
//
// 输入: 若干 Zone (来自 zone_partition) + 全局可达区 mask + 栅格几何
// 输出: 有序覆盖路径 (Pose2D 序列) + 每区/总计指标
//
// 规划规则:
//   * 每个分区只用一个扫掠方向, 0°/90° 两种都算, 取 "长度 + 惩罚*转弯" 更短者
//   * 行内被障碍切开的段按最近端贪心连接
//   * 需要绕障时在分区分割内做栅格 BFS (8 邻接 + 视线捷径)
//   * 分区之间最近邻排序, 用全局可达区连接
//   * 小角度转向边走边转, 只在换行/换区时原地转
//
// 只依赖 OpenCV core 与 coverage_planner 的几何类型, 不依赖 ROS.
// ============================================================================
#ifndef ROSIWIT_COVERAGE_PLANNER__ZONE_COVERAGE_PLANNER_HPP_
#define ROSIWIT_COVERAGE_PLANNER__ZONE_COVERAGE_PLANNER_HPP_

#include <vector>

#include <opencv2/core.hpp>

#include "coverage_planner/polygon_coverage_planner.hpp"
#include "coverage_planner/zone_partition.hpp"

namespace coverage_planner {

struct ZonePlanConfig {
  double sweep_width = 0.5;   // 清扫宽度 m (行距 = sweep*(1-overlap))
  double overlap = 0.05;      // 行距重叠比例
  double turn_penalty = 0.4;  // 选方向时: 长度 + penalty * 转弯数
  bool connect_zones = true;  // 分区之间是否用可达区连接
};

struct ZonePlanStats {
  double length = 0.0;  // m
  int turns = 0;        // = rotations + moving_turns
  int rotations = 0;    // 原地转
  int moving_turns = 0; // 行进中航向突变 (>45°)
  int lanes = 0;        // 行数
  int intervals = 0;    // 行内被障碍切开的段数
  int bfs_calls = 0;    // 绕障 BFS 次数
  int bfs_points = 0;   // BFS 路径拐点总数
};

struct ZonePath {
  int zone_id = -1;
  std::vector<Pose2D> poses;
  ZonePlanStats stats;
  bool valid = false;
};

struct ZonePlanResult {
  std::vector<Pose2D> poses;   // 完整路径 (按分区访问顺序拼接)
  std::vector<ZonePath> zones; // 每区结果
  std::vector<int> order;      // 分区访问顺序 (zone id)
  ZonePlanStats stats;         // 总计
};

/// 统计路径里的原地转 / 行进转向.
void countPathTurns(const std::vector<Pose2D> & poses, int * rotations, int * moving_turns);

/// 兼容旧接口: 原地转 + 行进转向 (>45°).
int countSharpTurns(const std::vector<Pose2D> & poses);

class ZoneCoveragePlanner {
public:
  explicit ZoneCoveragePlanner(const GridGeometry & geometry) : geom_(geometry) {}

  /// 单分区规划; start_hint 用于选择入口 (世界坐标).
  ZonePath planZone(const Zone & zone, const ZonePlanConfig & config,
                    const Vec2 & start_hint) const;

  /// 多分区: 最近邻排序 + 每区选方向 + 分区连接.
  ZonePlanResult planZones(const std::vector<Zone> & zones,
                           const cv::Mat & reachable,
                           const ZonePlanConfig & config) const;

  const GridGeometry & geometry() const { return geom_; }

private:
  GridGeometry geom_;
};

}  // namespace coverage_planner

#endif  // ROSIWIT_COVERAGE_PLANNER__ZONE_COVERAGE_PLANNER_HPP_
