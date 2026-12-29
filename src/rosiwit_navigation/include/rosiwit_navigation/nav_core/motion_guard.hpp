#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation {
namespace core {

// Compare the last actual output with fresh odometry. Deliberate safety stops
// and teleoperation do not constitute an unresponsive navigation command.
class MotionResponseGuard {
public:
  void reset() { since_ = -1; }

  bool blocked(int64_t now_ms, double timeout, const VelocityCommand & output,
               const VelocityCommand & measured) {
    // Timed MPPI profiles can start at 0.02 m/s. Keep the stationary
    // threshold below that speed so real creep still counts as a response.
    if (!(timeout > 0) ||
        (std::abs(output.linear_x) < 0.015 && std::abs(output.angular_z) < 0.06) ||
        std::abs(measured.linear_x) >= 0.007 || std::abs(measured.angular_z) >= 0.025) {
      reset();
      return false;
    }
    if (since_ < 0 || now_ms < since_) since_ = now_ms;
    return now_ms - since_ >= timeout * 1000.0;
  }

private:
  int64_t since_ = -1;
};

// Track explicit zero-length yaw primitives once per installed path. A dense
// sequence of translation samples is never a turn, even at low speed.
class PathRotationTracker {
public:
  void reset() { cursor_ = 0; active_ = false; direction_ = 0; }

  bool step(const Path & path, const Pose2D & pose, double tolerance, double max_w,
            double decel, double & w, double current_w = 0.0) {
    const auto & pts = path.points;
    w = 0;
    if (cursor_ + 1 >= pts.size()) return false;
    if (!active_) {
      double best = pose.distanceTo(pts[cursor_].pose);
      double arc = 0;
      for (size_t i = cursor_ + 1; i < pts.size(); ++i) {
        arc += pts[i].pose.distanceTo(pts[i - 1].pose);
        if (arc > 0.6) break;
        const double d = pose.distanceTo(pts[i].pose);
        if (d < best) { cursor_ = i; best = d; }
      }
      if (best > 0.07) return false;
      const auto & pivot = pts[cursor_].pose;
      size_t end = cursor_;
      while (end + 1 < pts.size() && pts[end + 1].pose.distanceTo(pivot) < 1e-6 &&
             std::abs(pts[end + 1].velocity_x) < 1e-6) ++end;
      // Final yaw belongs to the action's arrival policy.
      if (end == cursor_ || end + 1 == pts.size()) return false;
      cursor_ = end;
      active_ = true;
    }
    const double delta = pts[cursor_].pose.theta - pose.theta;
    const double error = std::atan2(std::sin(delta), std::cos(delta));
    if (std::abs(error) <= std::max(0.02, tolerance)) {
      active_ = false;
      direction_ = 0;
      return true;  // One zero-output cycle before tracking the outgoing segment.
    }
    direction_ = error < 0 ? -1 : 1;
    const double a = std::max(0.01, decel);
    const double lag = 0.15 * a;
    const double mag = std::min({max_w, 1.8 * std::abs(error),
                                 std::sqrt(lag * lag + 2 * a * std::abs(error)) - lag});
    // 只有误差比例项会在执行滞后/减速窗口下过冲并反复反向 (原地左右摆头).
    // 用实测角速度做阻尼制动, 过冲时先减速再回正.
    const double damp = 0.45 * current_w;
    w = std::clamp(direction_ * mag - damp, -max_w, max_w);
    return true;
  }

private:
  size_t cursor_ = 0;
  bool active_ = false;
  int direction_ = 0;
};

}  // namespace core
}  // namespace rosiwit_navigation
