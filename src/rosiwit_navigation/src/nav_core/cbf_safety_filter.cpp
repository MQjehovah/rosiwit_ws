// ============================================================================
// cbf_safety_filter.cpp — 见 cbf_safety_filter.hpp
// ============================================================================
#include "rosiwit_navigation/nav_core/cbf_safety_filter.hpp"

#include <algorithm>

#include "rosiwit_navigation/nav_core/footprint.hpp"
#include <cmath>
#include <limits>
#include <vector>

namespace rosiwit_navigation
{
namespace core
{

namespace
{

// "没有障碍约束" 时用的 clearance; 仅用于诊断, 不参与数值比较.
constexpr double kLargeClearance = 1e9;
constexpr double kTieEps = 1e-12;

double clampValue(double value, double lo, double hi)
{
  return std::max(lo, std::min(hi, value));
}

/// 以 max_delta 为步长把 value 拉向 target (不会越过 target).
double moveToward(double value, double target, double max_delta)
{
  if (max_delta <= 0.0) { return value; }
  if (value < target) { return std::min(target, value + max_delta); }
  if (value > target) { return std::max(target, value - max_delta); }
  return target;
}

double normalizeAngle(double angle)
{
  if (!std::isfinite(angle)) { return 0.0; }
  while (angle > M_PI) { angle -= 2.0 * M_PI; }
  while (angle < -M_PI) { angle += 2.0 * M_PI; }
  return angle;
}

}  // namespace

bool CbfSafetyFilter::initialize(const CbfConfig & config)
{
  initialized_ = false;
  config_ = config;

  if (!std::isfinite(config_.max_v) || config_.max_v <= 0.0 ||
      !std::isfinite(config_.max_w) || config_.max_w <= 0.0 ||
      !std::isfinite(config_.max_accel) || config_.max_accel <= 0.0 ||
      !std::isfinite(config_.max_angular_accel) || config_.max_angular_accel <= 0.0 ||
      !std::isfinite(config_.min_dist) || config_.min_dist < 0.0 ||
      !std::isfinite(config_.horizon) || config_.horizon <= 0.0 ||
      !std::isfinite(config_.dt) || config_.dt <= 0.0) {
    return false;
  }

  config_.v_samples = std::max(3, config_.v_samples);
  config_.w_samples = std::max(3, config_.w_samples);
  if (!std::isfinite(config_.brake_decel) || config_.brake_decel <= 0.0) {
    config_.brake_decel = config_.max_accel;
  }
  if (!std::isfinite(config_.footprint_spacing) || config_.footprint_spacing <= 0.0) {
    config_.footprint_spacing = 0.10;
  }
  if (!std::isfinite(config_.w_smooth_weight) || config_.w_smooth_weight < 0.0) {
    config_.w_smooth_weight = 0.0;
  }

  footprint_samples_ = sampleFootprint(config_.footprint, config_.footprint_spacing);
  last_ = VelocityCommand();
  fallback_active_ = false;
  last_min_clearance_ = kLargeClearance;
  initialized_ = true;
  return true;
}

void CbfSafetyFilter::reset()
{
  last_ = VelocityCommand();
  fallback_active_ = false;
  last_min_clearance_ = kLargeClearance;
}

double CbfSafetyFilter::poseClearance(const Pose2D & pose,
                                      const ObstacleArray & obstacles) const
{
  double best = kLargeClearance;

  // 代价地图: 用精确欧氏距离场 (未知格已在 update() 里当障碍).
  if (distance_.ready()) {
    const double clearance = distance_.footprintClearance(pose, footprint_samples_);
    if (clearance < 0.0) {
      // 局部地图窗口外 = "不知道" -> 按不可行处理, 绝不假装安全.
      return -1.0;
    }
    best = std::min(best, clearance);
  }

  // 预测障碍圆: 圆心到 footprint 采样点的距离 - 半径.
  if (!obstacles.empty()) {
    const double c = std::cos(pose.theta);
    const double s = std::sin(pose.theta);
    if (footprint_samples_.empty()) {
      for (const auto & ob : obstacles) {
        if (!std::isfinite(ob.x) || !std::isfinite(ob.y) || !std::isfinite(ob.radius)) {
          continue;
        }
        const double radius = std::max(0.0, ob.radius);
        best = std::min(best, std::hypot(pose.x - ob.x, pose.y - ob.y) - radius);
      }
    } else {
      for (const auto & ob : obstacles) {
        if (!std::isfinite(ob.x) || !std::isfinite(ob.y) || !std::isfinite(ob.radius)) {
          continue;
        }
        const double radius = std::max(0.0, ob.radius);
        for (const auto & q : footprint_samples_) {
          const double wx = pose.x + c * q.first - s * q.second;
          const double wy = pose.y + s * q.first + c * q.second;
          best = std::min(best, std::hypot(wx - ob.x, wy - ob.y) - radius);
        }
      }
    }
  }

  return best;
}

bool CbfSafetyFilter::trajectorySafe(const Pose2D & start, double v, double w,
                                     const ObstacleArray & obstacles,
                                     double & min_clearance) const
{
  min_clearance = kLargeClearance;
  const double sim_dt = (config_.dt > 1e-4) ? config_.dt : 0.1;

  double x = start.x;
  double y = start.y;
  double theta = normalizeAngle(start.theta);

  auto check = [&]() {
      const double clearance = poseClearance(Pose2D(x, y, theta), obstacles);
      min_clearance = std::min(min_clearance, clearance);
      return clearance >= config_.min_dist;
    };

  // 1) 常速前向仿真: 候选 (v, w) 保持整个 horizon.
  if (!check()) { return false; }
  const int steps = std::max(1, static_cast<int>(std::ceil(config_.horizon / sim_dt)));
  for (int k = 0; k < steps; ++k) {
    x += v * std::cos(theta) * sim_dt;
    y += v * std::sin(theta) * sim_dt;
    theta = normalizeAngle(theta + w * sim_dt);
    if (!check()) { return false; }
  }

  // 2) 末端制动仿真: 按 brake_decel 把 (v, w) 拉到 0, 确认"沿轨迹能停住".
  const double dv_step = config_.brake_decel * sim_dt;
  const double dw_step = config_.max_angular_accel * sim_dt;
  double brake_v = v;
  double brake_w = w;
  int guard = 0;
  while ((std::fabs(brake_v) > 1e-4 || std::fabs(brake_w) > 1e-4) && guard++ < 500) {
    brake_v = moveToward(brake_v, 0.0, dv_step);
    brake_w = moveToward(brake_w, 0.0, dw_step);
    x += brake_v * std::cos(theta) * sim_dt;
    y += brake_v * std::sin(theta) * sim_dt;
    theta = normalizeAngle(theta + brake_w * sim_dt);
    if (!check()) { return false; }
  }

  return true;
}

VelocityCommand CbfSafetyFilter::brakeFallback(double dt) const
{
  VelocityCommand fallback;
  fallback.linear_x = clampValue(
    moveToward(last_.linear_x, 0.0, config_.max_accel * dt),
    -config_.max_v, config_.max_v);
  fallback.angular_z = clampValue(
    moveToward(last_.angular_z, 0.0, config_.max_angular_accel * dt),
    -config_.max_w, config_.max_w);
  fallback.lateral_y = 0.0;
  return fallback;
}

VelocityCommand CbfSafetyFilter::filter(const Pose2D & pose,
                                        const VelocityCommand & desired,
                                        const CostmapGrid & costmap,
                                        const ObstacleArray & predicted_obstacles,
                                        double dt)
{
  fallback_active_ = false;
  last_min_clearance_ = kLargeClearance;

  // 未初始化时不改变上层行为 (fail-open): 调用方必须保证 initialize() 成功.
  // 差速底盘没有横移, 但仍然把 lateral_y 清掉.
  if (!initialized_) {
    VelocityCommand passthrough = desired;
    passthrough.lateral_y = 0.0;
    return passthrough;
  }

  const double dt_eff =
    (std::isfinite(dt) && dt > 1e-4) ? std::min(0.5, dt) : config_.dt;

  const double desired_v = clampValue(desired.linear_x, -config_.max_v, config_.max_v);
  const double desired_w = clampValue(desired.angular_z, -config_.max_w, config_.max_w);

  // 加速度窗口: 本拍只能到达这些速度.
  const double v_lo = std::max(-config_.max_v,
                               last_.linear_x - config_.max_accel * dt_eff);
  const double v_hi = std::min(config_.max_v,
                               last_.linear_x + config_.max_accel * dt_eff);
  const double w_lo = std::max(-config_.max_w,
                               last_.angular_z - config_.max_angular_accel * dt_eff);
  const double w_hi = std::min(config_.max_w,
                               last_.angular_z + config_.max_angular_accel * dt_eff);

  // 用当前局部代价地图重建距离场 (窗口外由 poseClearance 按不可行处理).
  distance_.update(costmap);

  auto pushUnique = [](std::vector<double> & values, double value) {
      for (const double existing : values) {
        if (std::fabs(existing - value) < 1e-9) { return; }
      }
      values.push_back(value);
    };

  // 线速度候选: 均匀网格 + 精确 desired + 当前值 + 单调边界 + 0.
  std::vector<double> v_candidates;
  v_candidates.reserve(static_cast<size_t>(config_.v_samples) + 6);
  for (int i = 0; i < config_.v_samples; ++i) {
    const double ratio = static_cast<double>(i) / static_cast<double>(config_.v_samples - 1);
    pushUnique(v_candidates, v_lo + ratio * (v_hi - v_lo));
  }
  pushUnique(v_candidates, clampValue(desired_v, v_lo, v_hi));
  pushUnique(v_candidates, clampValue(last_.linear_x, v_lo, v_hi));
  pushUnique(v_candidates, v_lo);
  pushUnique(v_candidates, v_hi);
  if (v_lo <= 0.0 && v_hi >= 0.0) { pushUnique(v_candidates, 0.0); }

  // 角速度候选.
  std::vector<double> w_candidates;
  w_candidates.reserve(static_cast<size_t>(config_.w_samples) + 6);
  for (int i = 0; i < config_.w_samples; ++i) {
    const double ratio = static_cast<double>(i) / static_cast<double>(config_.w_samples - 1);
    pushUnique(w_candidates, w_lo + ratio * (w_hi - w_lo));
  }
  pushUnique(w_candidates, clampValue(desired_w, w_lo, w_hi));
  pushUnique(w_candidates, clampValue(last_.angular_z, w_lo, w_hi));
  pushUnique(w_candidates, w_lo);
  pushUnique(w_candidates, w_hi);
  if (w_lo <= 0.0 && w_hi >= 0.0) { pushUnique(w_candidates, 0.0); }

  const double v_scale = std::max(0.2, config_.max_v);
  const double w_scale = std::max(0.2, config_.max_w);

  bool found = false;
  double best_score = std::numeric_limits<double>::infinity();
  VelocityCommand best;

  for (const double v : v_candidates) {
    for (const double w : w_candidates) {
      double min_clearance = 0.0;
      if (!trajectorySafe(pose, v, w, predicted_obstacles, min_clearance)) {
        continue;
      }

      // 归一化二次代价: 速度误差 + 角速度误差 + ω 平滑项.
      const double ev = (v - desired_v) / v_scale;
      const double ew = (w - desired_w) / w_scale;
      const double sw = (w - last_.angular_z) / w_scale;
      const double score =
        ev * ev + 0.5 * ew * ew + config_.w_smooth_weight * sw * sw;

      // 代价相同时选 clearance 更大的 (保守).
      if (!found || score < best_score - kTieEps ||
          (std::fabs(score - best_score) <= kTieEps &&
           min_clearance > last_min_clearance_)) {
        found = true;
        best_score = score;
        best = VelocityCommand(v, 0.0, w);
        last_min_clearance_ = min_clearance;
      }
    }
  }

  if (found) {
    last_ = best;
    return best;
  }

  // 无可行解: 最大减速 (v、ω 各自向 0 靠), 不瞬时归零.
  fallback_active_ = true;
  const VelocityCommand fallback = brakeFallback(dt_eff);
  last_min_clearance_ = poseClearance(pose, predicted_obstacles);
  last_ = fallback;
  return fallback;
}

}  // namespace core
}  // namespace rosiwit_navigation
