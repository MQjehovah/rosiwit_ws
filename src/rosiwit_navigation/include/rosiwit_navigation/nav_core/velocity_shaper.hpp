// ============================================================================
// velocity_shaper.hpp —— 速度指令整形 (对齐 nav2_velocity_smoother 的机制)
//
// 为什么要有它: 加速度限制原来写在每个控制器内部, 且 dt 硬编码 0.1s ——
// controller_frequency 一改, 实际加速度就跟着翻倍. 这里把
//   * 绝对限幅 (max_v / max_w)
//   * 加速度限幅 (按真实 dt)
//   * deadband (小于阈值置零, 防止憋电流/抖)
// 统一放在"指令唯一出口"里做, 控制器只管出理想速度.
// 超时回零(deadman)由调用方的看门狗负责: 没指令时反复调 shape(零) 即可平滑停.
// ============================================================================
#ifndef ROSIWIT_NAVIGATION__NAV_CORE__VELOCITY_SHAPER_HPP_
#define ROSIWIT_NAVIGATION__NAV_CORE__VELOCITY_SHAPER_HPP_

#include <algorithm>
#include <cmath>

#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation
{
namespace core
{

struct VelocityShaperConfig
{
  double max_v = 1.0;         // 绝对上限 (m/s)
  double max_w = 1.5;         // 绝对上限 (rad/s)
  double max_acc_v = 0.5;     // m/s^2
  double max_acc_w = 1.0;     // rad/s^2
  double max_jerk_v = 0.0;    // m/s^3, 0 = 不限 (旧行为); >0 时加速度按 jerk 爬坡
  double max_jerk_w = 0.0;    // rad/s^3
  double deadband_v = 0.0;    // m/s
  double deadband_w = 0.0;    // rad/s
};

class VelocityShaper
{
public:
  void configure(const VelocityShaperConfig & config) { config_ = config; }

  const VelocityShaperConfig & config() const { return config_; }

  /// 按 dt 秒限幅. dt <= 0 视为 1 个控制周期.
  VelocityCommand shape(const VelocityCommand & cmd, double dt)
  {
    const double step = (dt > 1e-4) ? dt : 0.1;
    VelocityCommand out;
    out.lateral_y = cmd.lateral_y;
    out.linear_x = shapeAxis(cmd.linear_x, last_.linear_x, acc_v_, step,
                             config_.max_v, config_.max_acc_v, config_.max_jerk_v);
    out.angular_z = shapeAxis(cmd.angular_z, last_.angular_z, acc_w_, step,
                              config_.max_w, config_.max_acc_w, config_.max_jerk_w);
    if (std::fabs(out.linear_x) < config_.deadband_v) { out.linear_x = 0.0; }
    if (std::fabs(out.angular_z) < config_.deadband_w) { out.angular_z = 0.0; }
    last_ = out;
    return out;
  }

  void reset()
  {
    last_ = VelocityCommand();
    acc_v_ = 0.0;
    acc_w_ = 0.0;
  }

  const VelocityCommand & last() const { return last_; }

  // A downstream limiter may have changed one or both axes. Never ramp
  // from a speed that the base did not actually receive.
  void reconcile(const VelocityCommand & applied)
  {
    if (std::fabs(applied.linear_x-last_.linear_x) > 1e-6) acc_v_=0;
    if (std::fabs(applied.angular_z-last_.angular_z) > 1e-6) acc_w_=0;
    last_=applied;
  }

private:
  // Predictively limit acceleration so that ramping it back to zero at the
  // configured jerk cannot carry velocity past the target (C05).
  static double maxNoOvershootAccel(double remaining, double step, double jerk)
  {
    if (remaining <= 0.0) return 0.0;
    if (jerk <= 0.0) return remaining / step;
    auto area = [&](double a) {
      const double jstep = jerk * step;
      const long n = std::max(0L, static_cast<long>(
        std::ceil(a / jstep)) - 1L);
      double sum = a * step;
      if (n > 0) {
        sum += (static_cast<double>(n) * a -
                0.5 * jstep * static_cast<double>(n) * static_cast<double>(n + 1)) * step;
      }
      return sum;
    };
    double lo = 0.0;
    double hi = remaining / step;
    // Grow hi until the predicted ramp area exceeds the remaining gap.
    int guard = 0;
    while (area(hi) <= remaining && guard++ < 64) hi *= 2.0;
    for (int i = 0; i < 60; ++i) {
      const double mid = 0.5 * (lo + hi);
      if (area(mid) <= remaining) lo = mid; else hi = mid;
    }
    return lo;
  }

  static double shapeAxis(
    double target, double current, double & acc, double step,
    double abs_max, double max_acc, double max_jerk)
  {
    target = std::max(-abs_max, std::min(abs_max, target));
    const double remaining = target - current;
    const double acc_limit = std::max(0.0, max_acc);
    if (max_jerk <= 0.0) {
      const double delta = acc_limit * step;
      const double out = std::max(current - delta, std::min(current + delta, target));
      acc = (out - current) / step;
      acc = std::max(-acc_limit, std::min(acc_limit, acc));
      return out;
    }
    const double jstep = max_jerk * step;
    const double lo = std::max(-acc_limit, acc - jstep);
    const double hi = std::min(acc_limit, acc + jstep);
    double chosen = 0.0;
    if (remaining > 1e-12) {
      const double a_limit = maxNoOvershootAccel(remaining, step, max_jerk);
      const double upper = std::min(hi, a_limit);
      chosen = (upper >= lo) ? upper : lo;
    } else if (remaining < -1e-12) {
      const double a_limit = maxNoOvershootAccel(-remaining, step, max_jerk);
      const double lower = std::max(lo, -a_limit);
      chosen = (lower <= hi) ? lower : hi;
    } else {
      chosen = std::max(lo, std::min(hi, 0.0));
    }
    double out = current + chosen * step;
    // Keep the absolute velocity bound and clamp tiny numerical residue.
    out = std::max(-abs_max, std::min(abs_max, out));
    if ((target - current) * (target - out) < 0.0) out = target;
    acc = (out - current) / step;
    acc = std::max(-acc_limit, std::min(acc_limit, acc));
    return out;
  }
  VelocityShaperConfig config_;
  VelocityCommand last_;
  double acc_v_ = 0.0;
  double acc_w_ = 0.0;
};

}  // namespace core
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION__NAV_CORE__VELOCITY_SHAPER_HPP_
