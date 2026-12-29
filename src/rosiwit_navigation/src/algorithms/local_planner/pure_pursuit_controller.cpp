#include "rosiwit_navigation/nav_core/logger.hpp"
#include "pure_pursuit_controller.hpp"
#include "rosiwit_navigation/nav_core/angular_braking.hpp"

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
  initialized_(false)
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
  first_ = 0;
  last_ = n ? n - 1 : 0;
  event_indices_.clear();
  s_.assign(n, 0.0);
  double last_v = n ? path_.points.front().velocity_x : 0.0;
  for (size_t i = 1; i < n; ++i) {
    s_[i] = s_[i - 1] + std::hypot(
      path_.points[i].pose.x - path_.points[i - 1].pose.x,
      path_.points[i].pose.y - path_.points[i - 1].pose.y);
    const double v = path_.points[i].velocity_x;
    if (s_[i] - s_[i-1] < 1e-4 ||
        (std::fabs(v) > 1e-6 && std::fabs(last_v) > 1e-6 && v * last_v < 0.0)) {
      event_indices_.push_back(i);
    }
    if (std::fabs(v) > 1e-6) last_v = v;
  }
}

void PurePursuitController::setPath(const core::Path& path)
{
  path_ = path;
  current_waypoint_idx_ = 0;
  rotate_dir_ = 0;
  progress_s_ = 0.0;
  rebuildArcLength();
  trajectory_ = core::TimedTrajectory();
  LOG_INFO(logger_, "Path set with %zu waypoints", path_.size());
}

void PurePursuitController::setCoverageLeg(size_t first, size_t last)
{
  if (first > last || last >= s_.size() || first < first_) return;
  // Geometry and the pivot executor define all stops in forward-only coverage.
  // A duplicate resampling point without a yaw change is not a stop.
  event_indices_.clear();
  first_ = first;
  last_ = last;
  current_waypoint_idx_ = first;
  progress_s_ = s_[first];
  rotate_dir_ = 0;
}

double PurePursuitController::remainingLegDistance() const
{
  return s_.empty() ? 0.0 : std::max(0.0, s_[last_] - progress_s_);
}

void PurePursuitController::setTrajectory(const core::TimedTrajectory& trajectory)
{
  if (!trajectory.valid || trajectory.points.size() != path_.points.size()) {
    trajectory_ = core::TimedTrajectory();
    return;
  }
  double previous = 0.0;
  for (const auto& tp : trajectory.points) {
    if (!std::isfinite(tp.s) || tp.s < previous || !std::isfinite(tp.v) || !std::isfinite(tp.w)) {
      trajectory_ = core::TimedTrajectory();
      return;
    }
    previous = tp.s;
  }
  trajectory_ = trajectory;
}

void PurePursuitController::projectToPath(const core::Pose2D& pose)
{
  const size_t n = path_.points.size();
  if (n == 0) return;
  if (s_.size() != n) rebuildArcLength();
  if (first_ == last_) {
    progress_s_ = s_[first_];
    current_waypoint_idx_ = first_;
    return;
  }
  // Search around current progress in arc length so parallel coverage rows
  // cannot normally steal the projection, while still allowing the pose to
  // fall back onto the true path after a long backoff/recovery displacement.
  auto projectRange = [&](size_t lo, size_t hi, double & out_d2,
                          size_t & out_i, double & out_t) {
    hi = std::min(hi, last_ - 1);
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
  while (lo > first_ && s_center - s_[lo - 1] <= kBackArc) { --lo; }
  size_t hi = center;
  while (hi < last_ && s_[hi + 1] - s_center <= kFwdArc) { ++hi; }

  double best_d2 = 0.0;
  size_t best_i = lo;
  double best_t = 0.0;
  projectRange(lo, hi, best_d2, best_i, best_t);
  if (best_d2 > 0.35 * 0.35) {
    double global_d2 = 0.0;
    size_t global_i = 0;
    double global_t = 0.0;
    projectRange(first_, last_ - 1, global_d2, global_i, global_t);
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
  if (s_query <= s_[first_]) return path_.points[first_].pose;
  if (s_query >= s_[last_]) return path_.points[last_].pose;
  auto it = std::lower_bound(s_.begin() + first_, s_.begin() + last_ + 1, s_query);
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
  auto next = std::upper_bound(event_indices_.begin(), event_indices_.end(), current_waypoint_idx_);
  while (next != event_indices_.end() && s_[*next] <= s_proj + 1e-4) ++next;
  return next == event_indices_.end() ? std::numeric_limits<double>::max() : s_[*next];
}

core::VelocityCommand PurePursuitController::computeVelocityCommand(
  const core::Pose2D& current_pose,
  const core::VelocityCommand& current_velocity)
{
  if (!initialized_ || path_.empty()) {
    diagnostics_ = "pp idle";
    return core::VelocityCommand(0, 0, 0);
  }
  if (s_.size() != path_.points.size()) rebuildArcLength();
  projectToPath(current_pose);

  if (isGoalReached(current_pose)) {
    diagnostics_ = "pp goal reached";
    return {};
  }

  const double s_goal = s_[last_];
  const double s_proj = std::min(progress_s_, s_goal);
  const double remaining_arc = remainingLegDistance();
  const bool pivot = last_ + 1 < s_.size();
  const double event_s = eventArcAfter(s_proj);
  if ((pivot && remaining_arc < 0.02) || event_s - s_proj < 0.02) {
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

  // Enter alignment before the tracking speed reaches zero. Keep direction
  // across the +/-pi cut, but release it once the target is clearly in front.
  constexpr double rotate_threshold = 1.2;
  if (std::fabs(heading_err) >= 1.1 || (rotate_dir_ && std::fabs(heading_err) > 0.45)) {
    if (!rotate_dir_ || std::fabs(heading_err) < M_PI - 0.25)
      rotate_dir_ = heading_err > 0.0 ? 1 : -1;
    double w_mag = std::min(max_angular_velocity_, 2.0 * std::fabs(heading_err));
    if (config_.max_accel_theta > 0.0)
      w_mag = std::min(w_mag, core::angularBrakeLimit(
        heading_err, config_.max_accel_theta, config_.control_dt));
    diagnostics_ = "pp rotate";
    return core::VelocityCommand(0.0, 0.0, rotate_dir_ * w_mag);
  }
  rotate_dir_ = 0;

  double speed = max_linear_velocity_;
  double curvature = curvature_pp;
  const bool has_traj = trajectory_.valid &&
    trajectory_.points.size() == path_.points.size() && trajectory_.duration > 0.0;
  if (has_traj) {
    // Time-parameterised reference: preview one control step so a zero-speed
    // first sample does not pin the robot at standstill.
    const double s_eval = s_proj + std::min(0.05, remaining_arc * 0.5);
    const auto begin = trajectory_.points.begin();
    const auto it = std::lower_bound(begin + first_, begin + last_ + 1, s_eval,
      [](const core::TimedPoint& point, double query) { return point.s < query; });
    const size_t hi = std::min(last_, static_cast<size_t>(it - begin));
    const size_t lo = hi > first_ ? hi - 1 : first_;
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
  if (pivot && config_.max_accel_x > 0.0) {
    // Allow two control cycles of latency before braking at a mandatory stop.
    const double lag = 2.0 * config_.control_dt * config_.max_accel_x;
    speed = std::min(speed, std::sqrt(lag*lag + 2.0*config_.max_accel_x*remaining_arc) - lag);
  }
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
  if (last_ + 1 != s_.size() || remainingLegDistance() >= goal_tolerance_) return false;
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
  progress_s_ = 0.0;
  s_.clear();
  event_indices_.clear();
  first_ = last_ = 0;
  trajectory_ = core::TimedTrajectory();
  diagnostics_.clear();
}

void PurePursuitController::setVelocityLimit(double linear_x, double angular_z)
{
  max_linear_velocity_ = std::max(0.0, linear_x);
  max_angular_velocity_ = std::max(0.0, angular_z);
}

std::string PurePursuitController::getName() const { return controller_name_; }
std::string PurePursuitController::getVersion() const { return "1.1.0"; }

void PurePursuitController::setObstacles(const core::ObstacleArray& obstacles)
{
  (void)obstacles;
}

}  // namespace controllers
}  // namespace rosiwit_navigation
