// ============================================================================
// motion_metrics.hpp —— 运动指标 / 日志
//
// 给控制器/导航调试用: 按拍喂 (pose, cmd) 样本, 离线汇总速度、横向加速度、
// jerk、跟踪误差、停车/反向次数等指标, 并导出 JSON / CSV。
// 纯 C++17, 不依赖 ROS; 路径跟踪误差用滑动窗口搜索, 避免长路径全表扫描。
// ============================================================================
#ifndef ROSIWIT_NAVIGATION__NAV_CORE__MOTION_METRICS_HPP_
#define ROSIWIT_NAVIGATION__NAV_CORE__MOTION_METRICS_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation
{
namespace core
{

/// 单拍采样: 时间戳 + 位姿 + 实际速度指令 (+ 可选参考速度)。
struct MotionSample
{
  double t = 0.0;
  Pose2D pose;
  VelocityCommand cmd;
  double ref_v = 0.0;
  double ref_w = 0.0;
  bool has_ref = false;
};

/// 一次运动过程的汇总指标。
struct MotionMetricsSummary
{
  double duration = 0.0;       // s
  double distance = 0.0;       // m (相邻 pose 距离累加)
  double mean_v = 0.0;
  double max_v = 0.0;
  double mean_abs_w = 0.0;
  double max_abs_w = 0.0;
  double lat_accel_rms = 0.0;  // v*w 的 RMS
  double lat_accel_max = 0.0;
  double jerk_rms = 0.0;       // da/dt 的 RMS, a=dv/dt
  double jerk_max = 0.0;
  double track_err_mean = 0.0;  // 到 setPath 路径的最近距离
  double track_err_p95 = 0.0;
  double track_err_max = 0.0;
  double v_err_rms = 0.0;      // 与 ref_v 的误差 (只有 has_ref 时统计)
  int stops = 0;               // 运动后 |v|<0.02 连续 >=3 拍计一次
  int reversals = 0;           // v 符号翻转 (含 0 穿越, 忽略 |v|<0.01 的抖动)
  int samples = 0;
};

class MotionMetrics
{
public:
  void setPath(const Path & path);
  void reset();
  void add(const MotionSample & sample);
  MotionMetricsSummary summary() const;
  std::string toJson() const;              // 合法 JSON, 含 sample_data
  std::string toJsonSummary() const;       // 仅 summary (诊断话题用)
  bool writeCsv(const std::string & path) const;  // 每拍一行

private:
  /// 计算单拍派生量: 横向加速度 / jerk / 路径最近距离。
  void computeDerived(size_t index);
  /// setPath 后按时间顺序重算历史样本的路径误差 (窗口状态重置)。
  void recomputeTrackErrors();
  /// 返回 pose 到路径的最近距离; 路径点数 < 2 时返回 0 且 valid=false。
  double nearestPathDistance(const Pose2D & pose, bool & valid);

  Path path_;
  std::vector<MotionSample> samples_;
  // 与 samples_ 一一对应的派生量, 便于 summary 与 CSV 复用。
  std::vector<double> jerk_;
  std::vector<double> lat_accel_;
  std::vector<double> track_err_;
  std::vector<bool> track_valid_;

  // 路径最近点滑动窗口状态。
  bool window_initialized_ = false;
  std::size_t window_center_ = 0;
};

}  // namespace core
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION__NAV_CORE__MOTION_METRICS_HPP_
