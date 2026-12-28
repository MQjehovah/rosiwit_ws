#include "rosiwit_navigation/nav_core/logger.hpp"
#include "pure_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rosiwit_navigation
{
namespace controllers
{

namespace
{
double normAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}
}  // namespace

PurePursuitController::PurePursuitController()
: controller_name_("PurePursuitController"),
  logger_(core::Logger("PurePursuitController")),
  current_waypoint_idx_(0),
  max_linear_velocity_(0.5),
  max_angular_velocity_(1.0),
  lookahead_distance_(0.6),
  goal_tolerance_(0.1),
  initialized_(false),
  goal_reached_(false)
{
}

PurePursuitController::~PurePursuitController()
{
}

bool PurePursuitController::initialize(const core::ControllerConfig& config)
{
  config_ = config;
  lookahead_distance_ = config.lookahead_distance > 0.0
    ? config.lookahead_distance : 0.6;
  goal_tolerance_ = config.xy_goal_tolerance;
  max_linear_velocity_ = config.max_linear_velocity > 0.0
    ? config.max_linear_velocity : config.kinematics.max_velocity_x;
  max_angular_velocity_ = config.max_angular_velocity > 0.0
    ? config.max_angular_velocity : config.kinematics.max_velocity_theta;
  initialized_ = true;
  rotate_dir_ = 0;
  LOG_INFO(logger_, "Pure Pursuit Controller initialized with lookahead=%.2f, tolerance=%.2f, vmax=%.2f",
           lookahead_distance_, goal_tolerance_, max_linear_velocity_);
  return true;
}

void PurePursuitController::rebuildArcLength()
{
  const size_t n = path_.points.size();
  s_.assign(n, 0.0);
  for (size_t i = 1; i < n; ++i) {
    s_[i] = s_[i - 1] + std::hypot(
      path_.points[i].pose.x - path_.points[i - 1].pose.x,
      path_.points[i].pose.y - path_.points[i - 1].pose.y);
  }
}

void PurePursuitController::setPath(const core::Path& path)
{
  path_ = path;
  current_waypoint_idx_ = 0;
  goal_reached_ = false;
  rotate_dir_ = 0;
  progress_s_ = 0.0;
  rebuildArcLength();
  trajectory_ = core::TimedTrajectory();
  LOG_INFO(logger_, "Path set with %zu waypoints", path_.size());
}

void PurePursuitController::setTrajectory(const core::TimedTrajectory& trajectory)
{
  if (!trajectory.valid || trajectory.points.size() != path_.points.size()) {
    trajectory_ = core::TimedTrajectory();
    return;
  }
  trajectory_ = trajectory;
}

void PurePursuitController::projectToPath(const core::Pose2D& pose)
{
  const size_t n = path_.points.size();
  if (n == 0) return;
  if (s_.size() != n) rebuildArcLength();
  if (n == 1) {
    progress_s_ = 0.0;
    current_waypoint_idx_ = 0;
    return;
  }
  // Search around current progress in arc length so parallel coverage rows
  // cannot normally steal the projection, while still allowing the pose to
  // fall back onto the true path after a long backoff/recovery displacement.
  auto projectRange = [&](size_t lo, size_t hi, double & out_d2,
                          size_t & out_i, double & out_t) {
    hi = std::min(hi, n - 2);
    lo = std::min(lo, hi);
    out_d2 = std::numeric_limits<double>::max();
    out_i = lo;
    out_t = 0.0;
    for (size_t i = lo; i <= hi; ++i) {
      const auto& a = path_.points[i].pose;
      const auto& b = path_.points[i + 1].pose;
      const double dx = b.x - a.x;
      const double dy = b.y - a.y;
      const double len2 = dx * dx + dy * dy;
      double t = 0.0;
      if (len2 > 1e-12) {
        t = ((pose.x - a.x) * dx + (pose.y - a.y) * dy) / len2;
        t = std::max(0.0, std::min(1.0, t));
      }
      const double px = a.x + t * dx;
      const double py = a.y + t * dy;
      const double d2 = (pose.x - px) * (pose.x - px) +
                        (pose.y - py) * (pose.y - py);
      if (d2 < out_d2 - 1e-12 ||
          (std::fabs(d2 - out_d2) <= 1e-12 && i == out_i && t > out_t)) {
        out_d2 = d2;
        out_i = i;
        out_t = t;
      }
    }
  };

  const size_t center = std::min(current_waypoint_idx_, n - 1);
  const double s_center = s_[std::min(center, s_.size() - 1)];
  constexpr double kBackArc = 1.5;
  constexpr double kFwdArc = 4.0;
  size_t lo = center;
  while (lo > 0 && s_center - s_[lo - 1] <= kBackArc) { --lo; }
  size_t hi = center;
  while (hi + 1 < n && s_[hi + 1] - s_center <= kFwdArc) { ++hi; }

  double best_d2 = 0.0;
  size_t best_i = lo;
  double best_t = 0.0;
  projectRange(lo, hi, best_d2, best_i, best_t);
  if (best_d2 > 0.35 * 0.35) {
    double global_d2 = 0.0;
    size_t global_i = 0;
    double global_t = 0.0;
    projectRange(0, n - 2, global_d2, global_i, global_t);
    if (global_d2 + 1e-6 < best_d2) {
      best_d2 = global_d2;
      best_i = global_i;
      best_t = global_t;
    }
  }
  progress_s_ = s_[best_i] + best_t * (s_[best_i + 1] - s_[best_i]);
  current_waypoint_idx_ = std::min(n - 1, best_i + (best_t > 0.5 ? 1u : 0u));
}

core::Pose2D PurePursuitController::pointAtArc(double s_query) const
{
  const size_t n = path_.points.size();
  if (n == 0) return core::Pose2D();
  if (n == 1) return path_.points[0].pose;
  if (s_.size() != n) return path_.points.back().pose;
  if (s_query <= 0.0) return path_.points.front().pose;
  if (s_query >= s_.back()) {
    core::Pose2D p = path_.points.back().pose;
    return p;
  }
  auto it = std::lower_bound(s_.begin(), s_.end(), s_query);
  size_t hi = static_cast<size_t>(it - s_.begin());
  if (hi == 0) return path_.points.front().pose;
  size_t lo = hi - 1;
  const double seg = s_[hi] - s_[lo];
  const double t = seg > 1e-12 ? (s_query - s_[lo]) / seg : 0.0;
  const auto& a = path_.points[lo].pose;
  const auto& b = path_.points[hi].pose;
  core::Pose2D out;
  out.x = a.x + t * (b.x - a.x);
  out.y = a.y + t * (b.y - a.y);
  // Heading: use interpolation of stored headings; this keeps reverse and
  // explicit rotation segments meaningful, while tangent is used for paths
  // whose stored theta is not aligned with travel direction.
  const double da = normAngle(b.theta - a.theta);
  out.theta = normAngle(a.theta + t * da);
  return out;
}

double PurePursuitController::eventArcAfter(double s_proj) const
{
  const size_t n = path_.points.size();
  if (n < 2 || s_.size() != n) return std::numeric_limits<double>::max();
  double last_sign = 0.0;
  for (size_t i = 0; i <= current_waypoint_idx_ && i < n; ++i) {
    const double v = path_.points[i].velocity_x;
    if (v > 1e-6) last_sign = 1.0;
    else if (v < -1e-6) last_sign = -1.0;
  }
  for (size_t i = current_waypoint_idx_ + 1; i < n; ++i) {
    if (s_[i] <= s_proj + 1e-4) continue;
    const double v = path_.points[i].velocity_x;
    const double step = std::hypot(
      path_.points[i].pose.x - path_.points[i - 1].pose.x,
      path_.points[i].pose.y - path_.points[i - 1].pose.y);
    if (step < 1e-4) return s_[i];
    if (v > 1e-6 && last_sign < 0.0) return s_[i];
    if (v < -1e-6 && last_sign > 0.0) return s_[i];
    if (v > 1e-6) last_sign = 1.0;
    else if (v < -1e-6) last_sign = -1.0;
  }
  return std::numeric_limits<double>::max();
}

core::VelocityCommand PurePursuitController::computeVelocityCommand(
  const core::Pose2D& current_pose,
  const core::VelocityCommand& current_velocity)
{
  (void)current_velocity;
  if (!initialized_ || path_.empty()) {
    diagnostics_ = "pp idle";
    return core::VelocityCommand(0, 0, 0);
  }
  if (s_.size() != path_.points.size()) rebuildArcLength();
  projectToPath(current_pose);

  if (s_.size() == 2 && s_.back() < 1e-9) {
    goal_reached_ = true;
    return core::VelocityCommand(0, 0, 0);
  }

  const size_t lookahead_idx = findLookaheadPoint(current_pose);
  (void)lookahead_idx;
  if (isGoalReached(current_pose) && s_.back() - progress_s_ < goal_tolerance_) {
    goal_reached_ = true;
    diagnostics_ = "pp goal reached";
    return core::VelocityCommand(0, 0, 0);
  }

  const double s_goal = s_.back();
  const double s_proj = std::min(progress_s_, s_goal);
  const double remaining_arc = std::max(0.0, s_goal - s_proj);
  const double event_s = eventArcAfter(s_proj);
  if (event_s > s_proj && event_s - s_proj < 0.02) {
    diagnostics_ = "pp stop event";
    return core::VelocityCommand(0, 0, 0);
  }

  // Local curvature over arc length (independent of point spacing).
  const double window = std::max(0.20, lookahead_distance_);
  const core::Pose2D h0 = pointAtArc(s_proj);
  const core::Pose2D h1 = pointAtArc(std::min(s_goal, s_proj + window));
  const double sample_arc = std::max(0.05, std::min(s_goal, s_proj + window) - s_proj);
  const double local_kappa = std::fabs(normAngle(h1.theta - h0.theta)) / sample_arc;

  const double la_min = config_.min_lookahead_distance > 0.0
    ? std::max(0.05, config_.min_lookahead_distance)
    : std::max(0.05, 0.5 * lookahead_distance_);
  const double la_max = config_.max_lookahead_distance > 0.0
    ? std::max(la_min, config_.max_lookahead_distance)
    : std::max(la_min, 1.5 * lookahead_distance_);
  double dynamic_lookahead = lookahead_distance_;
  if (config_.use_velocity_scaled_lookahead_dist && config_.lookahead_time > 0.0) {
    // 旧实现直接取 max_lookahead(.9m): 覆盖速度只有 0.4m/s 时前瞻仍是 0.9m,
    // 直线画龙/弯道切角. 按 nav2 语义用 v*lookahead_time, 再按曲率收缩.
    const double speed_now = std::fabs(current_velocity.linear_x);
    dynamic_lookahead = config_.lookahead_time * speed_now;
  }
  dynamic_lookahead = std::clamp(
    dynamic_lookahead / (1.0 + 1.5 * local_kappa), la_min, la_max);

  double target_s = std::min(s_goal, s_proj + dynamic_lookahead);
  // For a coarse two-point path, the endpoint encodes the requested arc;
  // interpolating linearly inside that chord would overestimate curvature.
  if (path_.points.size() == 2) target_s = s_goal;
  if (event_s < target_s) target_s = std::max(s_proj, event_s);
  const core::Pose2D target = pointAtArc(target_s);

  double dx = target.x - current_pose.x;
  double dy = target.y - current_pose.y;
  const double c = std::cos(current_pose.theta);
  const double sn = std::sin(current_pose.theta);
  const double local_x = dx * c + dy * sn;
  const double local_y = -dx * sn + dy * c;
  const double L = std::hypot(local_x, local_y);
  if (L < 1e-3) {
    diagnostics_ = "pp zero lookahead";
    return core::VelocityCommand(0, 0, 0);
  }
  const double curvature_pp = 2.0 * local_y / (L * L);
  const double heading_err = std::atan2(local_y, local_x);

  // Explicit rotation only for very large heading error.  The threshold is
  // moved out of the normal tracking range and smoothly blended.
  const double rotate_threshold = 1.2;
  if (std::fabs(heading_err) > rotate_threshold) {
    // 目标在正后方时 heading_err≈±π; 穿过分界线时 atan2 变号会让方向每拍
    // 左右翻转 (现场 yaw 在 -54° ↔ -175° 来回摆 6s). 开始转时锁存方向,
    // 直到转回前方区间再释放.
    if (rotate_dir_ == 0) { rotate_dir_ = heading_err > 0.0 ? 1 : -1; }
    const double ramp = std::min(1.0, (std::fabs(heading_err) - rotate_threshold) / 0.25);
    const double w_mag = std::min(max_angular_velocity_,
      std::max(0.15, 2.0 * std::fabs(heading_err))) * std::max(0.15, ramp);
    diagnostics_ = "pp rotate";
    return core::VelocityCommand(0.0, 0.0, static_cast<double>(rotate_dir_) * w_mag);
  }
  rotate_dir_ = 0;

  double speed = max_linear_velocity_;
  double curvature = curvature_pp;
  const bool has_traj = trajectory_.valid &&
    trajectory_.points.size() == path_.points.size() && trajectory_.duration > 0.0;
  if (has_traj) {
    // Time-parameterised reference: preview one control step so a zero-speed
    // first sample does not pin the robot at standstill.
    const double preview = std::min(remaining_arc, std::max(0.03, 0.05));
    const double s_eval = std::min(s_goal, s_proj + preview);
    size_t hi = 0;
    while (hi + 1 < trajectory_.points.size() &&
           trajectory_.points[hi].s < s_eval) {
      ++hi;
    }
    const size_t lo = hi > 0 ? hi - 1 : 0;
    const double s0 = trajectory_.points[lo].s;
    const double s1 = trajectory_.points[hi].s;
    const double t = s1 > s0 + 1e-9 ? (s_eval - s0) / (s1 - s0) : 0.0;
    const double v_ref = trajectory_.points[lo].v +
      t * (trajectory_.points[hi].v - trajectory_.points[lo].v);
    const double w_ref = trajectory_.points[lo].w +
      t * (trajectory_.points[hi].w - trajectory_.points[lo].w);
    speed = std::min(max_linear_velocity_, std::fabs(v_ref));
    if (std::fabs(v_ref) > 1e-4) {
      const double k_ref = w_ref / v_ref;
      curvature = k_ref + 0.7 * (curvature_pp - k_ref);
    }
    if (speed < 1e-4 && std::fabs(w_ref) < 1e-4) {
      diagnostics_ = "pp trajectory stop";
      return core::VelocityCommand(0, 0, 0);
    }
  } else {
    // Continuous curvature speed regulation (no |kappa| > 0.1 jump).
    if (std::fabs(curvature) > 1e-6 && max_angular_velocity_ > 0.0) {
      speed = std::min(speed, max_angular_velocity_ / std::fabs(curvature));
    }
    if (config_.slow_down_distance > 1e-6) {
      const double factor = std::clamp(
        remaining_arc / config_.slow_down_distance, 0.05, 1.0);
      speed *= factor;
    }
  }

  // Continuous heading-error speed scaling: 1 at aligned, 0 at rotate_threshold.
  const double cos_edge = std::cos(rotate_threshold);
  const double heading_factor = std::clamp(
    (std::cos(std::fabs(heading_err)) - cos_edge) / (1.0 - cos_edge), 0.0, 1.0);
  speed *= heading_factor;
  if (max_linear_velocity_ < 0.0) speed = std::max(speed, -max_linear_velocity_);
  speed = std::clamp(speed, 0.0, std::max(0.0, max_linear_velocity_));
  if (std::fabs(curvature) > 1e-6 && max_angular_velocity_ > 0.0) {
    speed = std::min(speed, max_angular_velocity_ / std::fabs(curvature));
  }
  double w = curvature * speed;
  w = std::clamp(w, -max_angular_velocity_, max_angular_velocity_);

  char buf[192];
  std::snprintf(buf, sizeof(buf), "pp s=%.2f/%.2f v=%.3f w=%.3f k=%.3f err=%.3f",
                s_proj, s_goal, speed, w, curvature, heading_err);
  diagnostics_ = buf;
  return core::VelocityCommand(speed, 0.0, w);
}

bool PurePursuitController::isGoalReached(const core::Pose2D& current_pose) const
{
  if (path_.empty()) return false;
  if (current_waypoint_idx_ + 3 < path_.points.size()) return false;
  const auto& goal = path_.points.back();
  const double distance = current_pose.distanceTo(goal.pose);
  return distance < goal_tolerance_;
}

size_t PurePursuitController::getCurrentWaypointIndex() const
{
  return current_waypoint_idx_;
}

double PurePursuitController::getProgress() const
{
  if (path_.empty()) return 1.0;
  if (!s_.empty() && s_.back() > 1e-9) {
    return std::clamp(progress_s_ / s_.back(), 0.0, 1.0);
  }
  return static_cast<double>(current_waypoint_idx_) / static_cast<double>(path_.size());
}

void PurePursuitController::reset()
{
  rotate_dir_ = 0;
  path_.points.clear();
  current_waypoint_idx_ = 0;
  goal_reached_ = false;
  progress_s_ = 0.0;
  s_.clear();
  trajectory_ = core::TimedTrajectory();
  diagnostics_.clear();
}

void PurePursuitController::setVelocityLimit(double linear_x, double angular_z)
{
  max_linear_velocity_ = linear_x;
  max_angular_velocity_ = angular_z;
}

std::string PurePursuitController::getName() const { return controller_name_; }
std::string PurePursuitController::getVersion() const { return "1.1.0"; }

void PurePursuitController::setObstacles(const core::ObstacleArray& obstacles)
{
  (void)obstacles;
}

size_t PurePursuitController::findLookaheadPoint(const core::Pose2D& current_pose)
{
  (void)current_pose;
  if (path_.empty()) return 0;
  return current_waypoint_idx_;
}

double PurePursuitController::calculateLookaheadDistance(double current_speed) const
{
  double dynamic_lookahead = config_.lookahead_gain * current_speed +
    config_.min_lookahead_distance;
  return std::clamp(dynamic_lookahead,
                    std::max(0.05, config_.min_lookahead_distance),
                    std::max(0.05, config_.max_lookahead_distance));
}

core::VelocityCommand PurePursuitController::purePursuitAlgorithm(
  const core::Pose2D& current_pose,
  const core::Pose2D& lookahead_point) const
{
  const double dx = lookahead_point.x - current_pose.x;
  const double dy = lookahead_point.y - current_pose.y;
  const double local_x = dx * std::cos(current_pose.theta) + dy * std::sin(current_pose.theta);
  const double local_y = -dx * std::sin(current_pose.theta) + dy * std::cos(current_pose.theta);
  const double L = std::hypot(local_x, local_y);
  if (L < 0.01) return core::VelocityCommand(0, 0, 0);
  const double curvature = 2.0 * local_y / (L * L);
  double v = max_linear_velocity_;
  if (std::fabs(curvature) > 1e-6 && max_angular_velocity_ > 0.0) {
    v = std::min(v, max_angular_velocity_ / std::fabs(curvature));
  }
  const double heading_err = std::atan2(local_y, local_x);
  const double cos_edge = std::cos(1.2);
  const double hf = std::clamp((std::cos(std::fabs(heading_err)) - cos_edge) /
                               (1.0 - cos_edge), 0.0, 1.0);
  v *= hf;
  return core::VelocityCommand(v, 0.0,
                               std::clamp(curvature * v, -max_angular_velocity_, max_angular_velocity_));
}

double PurePursuitController::normalizeAngle(double angle) const
{
  return normAngle(angle);
}

}  // namespace controllers
}  // namespace rosiwit_navigation
