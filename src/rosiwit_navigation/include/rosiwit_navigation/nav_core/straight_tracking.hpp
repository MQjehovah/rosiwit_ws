#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation
{
namespace core
{

// 只对连续的前进直线做小偏差反馈。弦长随速度增加，避免把弯道入口当成直线。
// 使用一段路径的弦而非最近的单条边，降低离散点切换带来的航向变化。
struct StraightTrack
{
  double lateral = 0.0;  // 左正，m
  double yaw = 0.0;      // 车头偏左为正，rad
  double weight = 0.0;

  double steer(double original, double previous, double dt) const
  {
    if (weight <= 0.0) return original;
    // 小误差下抑制逐帧反向修正，持续偏差仍有反馈。较大的纠偏缩短滤波时间。
    const double target = -1.8 * yaw - 1.55 * lateral;
    const double tau = 0.24 / (1.0 + 50.0 * target * target);
    const double feedback = previous + dt / (tau + dt) * (target - previous);
    return original + weight * (feedback - original);
  }
};

inline StraightTrack straightTrack(
    const Path & path, size_t start, const Pose2D & pose, double speed)
{
  if (start >= path.size() || speed < 0.0) return {};
  const auto & a = path.points[start].pose;
  const double look = std::max(0.9, 1.6 * speed);
  size_t end = start;
  double length = 0.0;
  while (length < look) {
    if (end + 1 >= path.size() || path.points[end].velocity_x < 0.0 ||
        (end != 0 && path.points[end].velocity_x == 0.0)) return {};
    const auto & p = path.points[end].pose;
    const auto & q = path.points[end + 1].pose;
    const double ds = std::hypot(q.x - p.x, q.y - p.y);
    if (ds < 1e-5) return {};  // 原地旋转或重复点
    length += ds;
    ++end;
  }
  if (path.points[end].velocity_x <= 0.0) return {};
  const auto & b = path.points[end].pose;
  const double chord = std::hypot(b.x - a.x, b.y - a.y);
  if (chord < length * 0.998) return {};
  const double x = (b.x - a.x) / chord, y = (b.y - a.y) / chord;
  auto cross = [&](const Pose2D & p) { return x * (p.y - a.y) - y * (p.x - a.x); };
  const double ahead = x * (b.x - pose.x) + y * (b.y - pose.y);
  if (ahead < 0.75 * look || ahead > chord + 0.25) return {};
  double deviation = 0.0;
  for (size_t i = start + 1; i < end; ++i) {
    deviation = std::max(deviation, std::fabs(cross(path.points[i].pose)));
  }
  const double delta = pose.theta - std::atan2(y, x);
  const double yaw = std::atan2(std::sin(delta), std::cos(delta));
  const double lateral = cross(pose);
  const double ratio = std::max({deviation / 0.012, std::fabs(lateral) / 0.10,
                                 std::fabs(yaw) / 0.14});
  return {lateral, yaw, std::clamp(2.0 * (1.0 - ratio), 0.0, 1.0)};
}

inline double straightReplanSpeed(
    const Path & path, const Pose2D & pose, const VelocityCommand & published)
{
  if (path.empty() || path.points.front().pose.distanceTo(pose) > 0.20 ||
      published.linear_x <= 0.0 || std::fabs(published.angular_z) > 0.10) return 0.0;
  const auto line = straightTrack(path, 0, pose, published.linear_x);
  return line.weight >= 1.0 ? published.linear_x : 0.0;
}

// Hybrid A* 首点是零速的起点标记，方向记录在到达下一点的边上。
// 仅在整段连续向前时恢复该方向；原地旋转的第一条边长为零，不能衔接。
inline double prepareStraightReplan(
    Path & path, const Pose2D & pose, const VelocityCommand & published)
{
  const double speed = straightReplanSpeed(path, pose, published);
  if (speed > 0.0 && path.points.front().velocity_x == 0.0) {
    path.points.front().velocity_x = path.points[1].velocity_x;
  }
  return speed;
}

}  // namespace core
}  // namespace rosiwit_navigation
