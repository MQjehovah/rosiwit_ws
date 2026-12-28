// ============================================================================
// speed_profile.hpp —— jerk 受限 + 曲率/侧向加速度约束的速度规划
//
// 输入是一串已重采样的位姿 (core::Path), 输出与输入点一一对应的
// (s, v, a, t, kappa, w) 参考速度剖面. 控制器可据此直接做前馈跟踪.
//
// 与 algorithms/support/trajectory_parameterizer 的区别:
//   * 本模块不依赖 planners 命名空间, 属于 ROS 无关的 nav_core;
//   * 显式做 jerk 限制 (多轮前后向加速度夹紧后重新积分), 而不是只限加速度;
//   * 曲率用弧长窗口切线角差, 并做对称低通, 对重采样点距不敏感;
//   * 支持混合前进/倒车路径, 速度符号逐点由 velocity_x 决定.
// ============================================================================
#ifndef ROSIWIT_NAVIGATION__NAV_CORE__SPEED_PROFILE_HPP_
#define ROSIWIT_NAVIGATION__NAV_CORE__SPEED_PROFILE_HPP_

#include <string>
#include <vector>

#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation
{
namespace core
{

struct SpeedProfileLimits
{
  double max_v = 0.8;             // 前进最大速度 (m/s, 绝对值)
  double max_accel = 0.6;         // m/s^2
  double max_decel = 0.6;         // m/s^2 (正数)
  double max_jerk = 2.0;          // m/s^3
  double max_lat_accel = 0.8;     // m/s^2
  double max_w = 1.2;             // rad/s
  double curvature_window_m = 0.25;  // 曲率估计的弧长窗口 (m)
  double start_speed = 0.0;  // 同向重规划的起速上限，仍受曲率和反向制动剖面约束
};

struct SpeedProfilePoint
{
  double s = 0.0;      // 累计弧长
  double v = 0.0;      // 参考线速度 (带符号, 倒车为负)
  double a = 0.0;      // 参考加速度 (带符号)
  double t = 0.0;      // 到达时刻
  double kappa = 0.0;  // 曲率 (1/m, 带符号)
  double w = 0.0;      // 前馈角速度 v*kappa
};

struct SpeedProfileResult
{
  std::vector<SpeedProfilePoint> points;  // 与 path.points 一一对应
  double duration = 0.0;
  bool valid = false;
  std::string error;
};

/// 计算速度剖面.
///
/// 约定:
///   * 路径终点停车 (v=0), 起点默认从 0 起步;
///   * 曲率限速同时考虑侧向加速度和角速度上限;
///   * 前进/倒车由每个点的 velocity_x 符号决定, 符号切换处速度归零;
///   * 输入少于 2 点 / 含 NaN / 总长为 0 时返回 valid=false 并给出 error.
SpeedProfileResult computeSpeedProfile(const Path & path, const SpeedProfileLimits & limits);

}  // namespace core
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION__NAV_CORE__SPEED_PROFILE_HPP_
