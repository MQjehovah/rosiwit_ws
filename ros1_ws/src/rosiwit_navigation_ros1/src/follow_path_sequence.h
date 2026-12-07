// follow_path_sequence.h — navi_cmd=3 多段路径的纯逻辑 (无 ROS, 可单测)
//
// path.json 的 "path" 是若干段. 厂商节点在一段结束后用 A* 连到下一段起点,
// 再把"连接 + 下一段"作为一条路径继续跟. 这里只放拼接/接头去重这类纯计算.
#ifndef ROSIWIT_NAVIGATION_ROS1__FOLLOW_PATH_SEQUENCE_H_
#define ROSIWIT_NAVIGATION_ROS1__FOLLOW_PATH_SEQUENCE_H_

#include <algorithm>
#include <cmath>
#include <vector>

#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation
{
namespace movebase
{

/// 段的初始朝向: 前两点切线; 点不足时用点自带 theta.
inline double segmentStartYaw(const std::vector<core::Pose2D> & segment)
{
  if (segment.size() >= 2) {
    const double dx = segment[1].x - segment[0].x;
    const double dy = segment[1].y - segment[0].y;
    if (std::hypot(dx, dy) > 1e-6) { return std::atan2(dy, dx); }
  }
  return segment.empty() ? 0.0 : segment.front().theta;
}

/// 拼接"到下一段起点的连接路径"与"下一段" (保留每点的 velocity_x 方向).
/// 接头处距离 < dedup_dist 的点丢掉, 避免最近点索引在接头来回跳.
inline core::Path composePathConnection(
  const core::Path & route,
  const core::Path & segment,
  double dedup_dist = 0.05)
{
  if (segment.points.empty()) { return route; }
  core::Path out = route;
  const core::Pose2D & s0 = segment.points.front().pose;
  while (!out.points.empty()) {
    const core::Pose2D & q = out.points.back().pose;
    if (std::hypot(q.x - s0.x, q.y - s0.y) < dedup_dist) {
      out.points.pop_back();
    } else {
      break;
    }
  }
  out.points.insert(out.points.end(), segment.points.begin(), segment.points.end());
  return out;
}

}  // namespace movebase
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION_ROS1__FOLLOW_PATH_SEQUENCE_H_
