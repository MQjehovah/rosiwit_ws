#include "nmpc_controller.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <type_traits>

#include "rosiwit_navigation/nav_core/footprint.hpp"

namespace rosiwit_navigation
{
namespace controllers
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr int kNX = 7;
constexpr int kNU = 2;
using Vec5 = Eigen::Matrix<double, kNX, 1>;
using Vec2 = Eigen::Matrix<double, kNU, 1>;
using Mat5 = Eigen::Matrix<double, kNX, kNX>;
using Mat2 = Eigen::Matrix<double, kNU, kNU>;
using Mat25 = Eigen::Matrix<double, kNX, kNU>;
using Mat52 = Eigen::Matrix<double, kNU, kNX>;
using Vec2Alloc = std::vector<Vec2, Eigen::aligned_allocator<Vec2>>;
using Mat52Alloc = std::vector<Mat52, Eigen::aligned_allocator<Mat52>>;

// The node may expose NMPC tunables on core::ControllerConfig (types.hpp is
// owned by the integration layer).  Detect them instead of hard-depending on
// that edit so this file also builds against the plain types.hpp.
template <typename T, typename = void>
struct HasNmpcConfigFields : std::false_type {};

template <typename T>
struct HasNmpcConfigFields<T, std::void_t<
    decltype(std::declval<const T &>().nmpc_horizon),
    decltype(std::declval<const T &>().nmpc_iterations),
    decltype(std::declval<const T &>().nmpc_weight_path),
    decltype(std::declval<const T &>().nmpc_goal_tolerance)>> : std::true_type {};

template <typename Cfg>
void applyConfigNmpc(const Cfg & config, NmpcParams * params)
{
  if constexpr (HasNmpcConfigFields<Cfg>::value) {
    params->horizon = config.nmpc_horizon;
    params->iterations = config.nmpc_iterations;
    params->weight_path = config.nmpc_weight_path;
    params->weight_heading = config.nmpc_weight_heading;
    params->weight_velocity = config.nmpc_weight_velocity;
    params->weight_accel = config.nmpc_weight_accel;
    params->weight_jerk = config.nmpc_weight_jerk;
    params->weight_alpha = config.nmpc_weight_alpha;
    params->weight_obstacle = config.nmpc_weight_obstacle;
    params->obstacle_dist = config.nmpc_obstacle_dist;
    params->goal_tolerance = config.nmpc_goal_tolerance;
  }
}

inline double normAngle(double a)
{
  while (a > kPi) { a -= 2.0 * kPi; }
  while (a < -kPi) { a += 2.0 * kPi; }
  return a;
}

core::Path resamplePath(const core::Path & in, double max_step)
{
  if (in.points.size() < 2 || max_step <= 1e-4) { return in; }
  const double step = std::max(0.02, max_step);
  core::Path out;
  out.points.reserve(in.points.size() * 3 + 1);
  out.points.push_back(in.points.front());
  for (size_t i = 1; i < in.points.size(); ++i) {
    const auto & a = in.points[i - 1].pose;
    const auto & b = in.points[i].pose;
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double dist = std::hypot(dx, dy);
    if (dist < 1e-6) {
      out.points.back().velocity_x = in.points[i].velocity_x;
      continue;
    }
    const int parts = std::max(1, static_cast<int>(std::ceil(dist / step)));
    const double tangent = std::atan2(dy, dx);
    const bool reverse =
      in.points[i - 1].velocity_x < -0.1 || in.points[i].velocity_x < -0.1;
    const double dtheta = normAngle(b.theta - a.theta);
    const double seg_v = std::fabs(in.points[i].velocity_x) >=
      std::fabs(in.points[i - 1].velocity_x) ?
      in.points[i].velocity_x : in.points[i - 1].velocity_x;
    for (int k = 1; k <= parts; ++k) {
      const double t = static_cast<double>(k) / static_cast<double>(parts);
      core::PathPoint p;
      p.pose.x = a.x + t * dx;
      p.pose.y = a.y + t * dy;
      p.pose.theta = reverse ? normAngle(a.theta + t * dtheta) : tangent;
      p.velocity_x = seg_v;
      p.velocity_theta = 0.0;
      out.points.push_back(p);
    }
  }
  return out;
}

void dynamics(const Vec5 & x, const Vec2 & u, double dt, double vmax, double wmax, Vec5 * xn)
{
  const double px = x[0] + x[3] * std::cos(x[2]) * dt;
  const double py = x[1] + x[3] * std::sin(x[2]) * dt;
  const double th = normAngle(x[2] + x[4] * dt);
  const double v = std::clamp(x[3] + u[0] * dt, -vmax, vmax);
  const double w = std::clamp(x[4] + u[1] * dt, -wmax, wmax);
  (*xn)[0] = px;
  (*xn)[1] = py;
  (*xn)[2] = th;
  (*xn)[3] = v;
  (*xn)[4] = w;
  (*xn)[5] = u[0];
  (*xn)[6] = u[1];
}

void jacobians(const Vec5 & x, double dt, Mat5 * A, Mat25 * B)
{
  A->setIdentity();
  (*A)(0, 2) = -x[3] * std::sin(x[2]) * dt;
  (*A)(0, 3) = std::cos(x[2]) * dt;
  (*A)(1, 2) = x[3] * std::cos(x[2]) * dt;
  (*A)(1, 3) = std::sin(x[2]) * dt;
  (*A)(2, 4) = dt;
  B->setZero();
  (*B)(3, 0) = dt;
  (*B)(4, 1) = dt;
  (*A)(5,5) = (*A)(6,6) = 0;
  (*B)(5,0) = (*B)(6,1) = 1;
}

/// Analytic gradient / Gauss-Newton Hessian of one stage cost.
struct Derivs
{
  Vec5 lx = Vec5::Zero();
  Vec2 lu = Vec2::Zero();
  Mat5 lxx = Mat5::Zero();
  Mat2 luu = Mat2::Zero();
  Mat52 lxu = Mat52::Zero();
};

double stageCost(
  const Vec5 & x, const Vec2 & u, double a_prev, const NmpcReference & ref,
  const NmpcParams & p, const core::ObstacleArray & obstacles, Derivs * d)
{
  const double c = std::cos(ref.theta);
  const double s = std::sin(ref.theta);
  const double dx = x[0] - ref.x;
  const double dy = x[1] - ref.y;
  const double e_lat = -s * dx + c * dy;
  const double e_theta = normAngle(x[2] - ref.theta);
  const double e_v = x[3] - ref.v;
  const double a = u[0];
  const double alpha = u[1];
  const double jerk = a - a_prev;

  double cost =
    p.weight_path * e_lat * e_lat +
    p.weight_heading * e_theta * e_theta +
    p.weight_velocity * e_v * e_v +
    p.weight_accel * a * a +
    p.weight_jerk * jerk * jerk +
    p.weight_alpha * alpha * alpha;

  if (d != nullptr) {
    d->lx.setZero();
    d->lu.setZero();
    d->lxx.setZero();
    d->luu.setZero();
    d->lxu.setZero();

    d->lx[0] = 2.0 * p.weight_path * e_lat * (-s);
    d->lx[1] = 2.0 * p.weight_path * e_lat * (c);
    d->lx[2] = 2.0 * p.weight_heading * e_theta;
    d->lx[3] = 2.0 * p.weight_velocity * e_v;
    d->lu[0] = 2.0 * p.weight_accel * a + 2.0 * p.weight_jerk * jerk;
    d->lu[1] = 2.0 * p.weight_alpha * alpha;

    d->lxx(0, 0) = 2.0 * p.weight_path * s * s;
    d->lxx(0, 1) = -2.0 * p.weight_path * s * c;
    d->lxx(1, 0) = d->lxx(0, 1);
    d->lxx(1, 1) = 2.0 * p.weight_path * c * c;
    d->lxx(2, 2) = 2.0 * p.weight_heading;
    d->lxx(3, 3) = 2.0 * p.weight_velocity;

    d->luu(0, 0) = 2.0 * (p.weight_accel + p.weight_jerk);
    d->luu(1, 1) = 2.0 * p.weight_alpha;
  }

  if (p.tool_weight > 0 || p.lag_weight > 0) {
    // Lateral error of the tool in the reference frame. The axial offset
    // turns yaw error into cross-track motion even when the axle is on path.
    const double ce = std::cos(e_theta), se = std::sin(e_theta);
    const double tool = e_lat + p.tool_x*se + p.tool_y*(ce-1);
    const double lag = c*dx + s*dy;
    cost += p.tool_weight*tool*tool + p.lag_weight*lag*lag;
    if (d) {
      Vec5 jt = Vec5::Zero(), jl = Vec5::Zero();
      jt[0] = -s; jt[1] = c; jt[2] = p.tool_x*ce - p.tool_y*se;
      jl[0] = c; jl[1] = s;
      d->lx += 2*(p.tool_weight*tool*jt + p.lag_weight*lag*jl);
      d->lxx += 2*(p.tool_weight*jt*jt.transpose() + p.lag_weight*jl*jl.transpose());
    }
  }
  // The two wheel jerk squares sum to 2*(j_v^2 + half_track^2*j_w^2).
  for (int i = 0; i < 2 && p.wheel_jerk_weight > 0; ++i) {
    const double weight = p.wheel_jerk_weight * (i == 0 ? 1. : p.half_track*p.half_track);
    const double delta = u[i] - x[5+i];
    cost += weight*delta*delta;
    if (d) {
      d->lu[i] += 2*weight*delta;
      d->lx[5+i] -= 2*weight*delta;
      d->luu(i,i) += 2*weight;
      d->lxx(5+i,5+i) += 2*weight;
      d->lxu(i,5+i) -= 2*weight;
    }
  }

  // Soft obstacle barrier: w * max(0, d_safe - d_surface)^2.
  if (!obstacles.empty()) {
    for (const auto & ob : obstacles) {
      const double rx = x[0] - ob.x;
      const double ry = x[1] - ob.y;
      const double r = std::hypot(rx, ry);
      const double surface = r - std::max(0.0, ob.radius);
      if (surface >= p.obstacle_dist) { continue; }
      const double pen = p.obstacle_dist - surface;
      cost += p.weight_obstacle * pen * pen;
      if (d != nullptr && r > 1e-6) {
        const double gx = -rx / r;  // d(surface)/d(px)
        const double gy = -ry / r;
        const double kg = 2.0 * p.weight_obstacle;
        d->lx[0] += kg * pen * gx;
        d->lx[1] += kg * pen * gy;
        d->lxx(0, 0) += kg * gx * gx;
        d->lxx(0, 1) += kg * gx * gy;
        d->lxx(1, 0) += kg * gx * gy;
        d->lxx(1, 1) += kg * gy * gy;
      }
    }
  }
  return cost;
}

double terminalCost(
  const Vec5 & x, const NmpcReference & ref, const NmpcParams & p, Derivs * d)
{
  const double c = std::cos(ref.theta);
  const double s = std::sin(ref.theta);
  const double dx = x[0] - ref.x;
  const double dy = x[1] - ref.y;
  const double e_lat = -s * dx + c * dy;
  const double e_theta = normAngle(x[2] - ref.theta);
  const double wp = 5.0 * p.weight_path;
  const double wh = 3.0 * p.weight_heading;
  double cost = wp * e_lat * e_lat + wh * e_theta * e_theta;

  if (d != nullptr) {
    d->lx.setZero();
    d->lu.setZero();
    d->lxx.setZero();
    d->luu.setZero();
    d->lxu.setZero();
    d->lx[0] = 2.0 * wp * e_lat * (-s);
    d->lx[1] = 2.0 * wp * e_lat * c;
    d->lx[2] = 2.0 * wh * e_theta;
    d->lxx(0, 0) = 2.0 * wp * s * s;
    d->lxx(0, 1) = -2.0 * wp * s * c;
    d->lxx(1, 0) = d->lxx(0, 1);
    d->lxx(1, 1) = 2.0 * wp * c * c;
    d->lxx(2, 2) = 2.0 * wh;
  }
  return cost;
}

}  // namespace

bool NmpcController::initialize(const core::ControllerConfig & config)
{
  cfg_ = config;
  applyConfigNmpc(config, &params_);
  params_.horizon = std::clamp(params_.horizon, 2, 200);
  params_.iterations = std::clamp(params_.iterations, 1, 20);
  max_vx_ = config.max_linear_velocity > 0.0 ? config.max_linear_velocity : 0.5;
  max_vw_ = config.max_angular_velocity > 0.0 ? config.max_angular_velocity : 1.0;
  max_ax_ = config.max_accel_x > 0.0 ? config.max_accel_x : 0.5;
  max_aw_ = config.max_accel_theta > 0.0 ? config.max_accel_theta : 1.0;
  dt_ = config.control_dt > 1e-4 ? config.control_dt : 0.1;
  if (!std::isfinite(config.tool_x) || !std::isfinite(config.tool_y) ||
      (config.nmpc_wheel_jerk_weight > 0 && !(config.drive_track > 0))) return false;
  params_.tool_x = config.tool_x;
  params_.tool_y = config.tool_y;
  params_.tool_weight = std::max(0., config.nmpc_tool_weight);
  params_.half_track = config.drive_track * 0.5;
  params_.wheel_jerk_weight = 2*std::max(0., config.nmpc_wheel_jerk_weight)/(dt_*dt_);
  params_.lag_weight = config.nmpc_contouring ? params_.weight_path : 0;
  goal_tol_ = params_.goal_tolerance > 0.0 ? params_.goal_tolerance :
    (config.xy_goal_tolerance > 0.0 ? config.xy_goal_tolerance : 0.10);

  footprint_ = config.footprint;
  footprint_samples_ = core::sampleFootprint(footprint_, config.footprint_sample_spacing);

  if (!path_.points.empty()) { rebuild(); }
  initialized_ = true;
  return true;
}

void NmpcController::setParams(const NmpcParams & params)
{
  params_ = params;
  params_.horizon = std::clamp(params_.horizon, 2, 200);
  params_.iterations = std::clamp(params_.iterations, 1, 20);
  params_.weight_path = std::max(0.0, params_.weight_path);
  params_.weight_heading = std::max(0.0, params_.weight_heading);
  params_.weight_velocity = std::max(0.0, params_.weight_velocity);
  params_.weight_accel = std::max(0.0, params_.weight_accel);
  params_.weight_jerk = std::max(0.0, params_.weight_jerk);
  params_.weight_alpha = std::max(0.0, params_.weight_alpha);
  params_.weight_obstacle = std::max(0.0, params_.weight_obstacle);
  params_.obstacle_dist = std::max(0.0, params_.obstacle_dist);
  params_.goal_tolerance = params_.goal_tolerance > 0.0 ? params_.goal_tolerance : 0.10;
  goal_tol_ = params_.goal_tolerance;
}

void NmpcController::setPath(const core::Path & path)
{
  const core::Path in = resamplePath(
    path, cfg_.path_resample_step > 0.0 ? cfg_.path_resample_step : 0.05);

  // A node may re-publish the same path every cycle.  Rebuilding then must not
  // throw away progress / the warm start, otherwise idx_ snaps back to 0.
  const bool same_goal = !path_.points.empty() && !in.points.empty() &&
    path_.points.back().pose.distanceTo(in.points.back().pose) < 0.30;
  const size_t old_size = path_.points.size();
  const size_t old_idx = idx_;
  const bool old_warm = warm_start_;
  const bool old_has_progress = has_last_progress_;
  const std::vector<Control> old_u = u_seq_;

  traj_ = {};
  path_ = in;
  rebuild();

  if (same_goal && old_size > 1 && path_.points.size() > 1) {
    const double ratio =
      static_cast<double>(old_idx) / static_cast<double>(old_size - 1);
    idx_ = std::min(
      path_.points.size() - 1,
      static_cast<size_t>(std::llround(
        ratio * static_cast<double>(path_.points.size() - 1))));
    s_cur_ = s_[idx_];
    has_last_progress_ = old_has_progress;
    if (static_cast<int>(old_u.size()) == std::max(1, params_.horizon)) {
      u_seq_ = old_u;
      warm_start_ = old_warm;
    }
  }
}

void NmpcController::setTrajectory(const core::TimedTrajectory & trajectory)
{
  traj_ = trajectory;
  rebuildRefVelocity();
}

void NmpcController::rebuild()
{
  s_.clear();
  kappa_.clear();
  v_curve_.clear();
  ref_v_.clear();
  s_total_ = 0.0;
  idx_ = 0;
  s_cur_ = 0.0;
  has_last_progress_ = false;
  u_seq_.clear();
  warm_start_ = false;
  last_a_ = 0.0;
  last_alpha_ = 0.0;
  last_cost_ = 0.0;

  const size_t n = path_.points.size();
  if (n >= 2) {
    s_.resize(n);
    s_[0] = 0.0;
    for (size_t i = 1; i < n; ++i) {
      s_[i] = s_[i - 1] + std::hypot(
        path_.points[i].pose.x - path_.points[i - 1].pose.x,
        path_.points[i].pose.y - path_.points[i - 1].pose.y);
    }
    s_total_ = s_.back();

    // Menger curvature over a +/-0.25 m arc window (robust to sparse points).
    kappa_.assign(n, 0.0);
    const double half_window = 0.25;
    for (size_t i = 0; i < n; ++i) {
      size_t a = i;
      double acc = 0.0;
      while (a > 0 && acc < half_window) {
        acc += s_[a] - s_[a - 1];
        --a;
      }
      size_t c = i;
      acc = 0.0;
      while (c + 1 < n && acc < half_window) {
        acc += s_[c + 1] - s_[c];
        ++c;
      }
      const auto & pa = path_.points[a].pose;
      const auto & pb = path_.points[i].pose;
      const auto & pc = path_.points[c].pose;
      const double ab = std::hypot(pb.x - pa.x, pb.y - pa.y);
      const double bc = std::hypot(pc.x - pb.x, pc.y - pb.y);
      const double ca = std::hypot(pc.x - pa.x, pc.y - pa.y);
      const double area2 = std::fabs(
        (pb.x - pa.x) * (pc.y - pa.y) - (pc.x - pa.x) * (pb.y - pa.y));
      if (ab > 1e-6 && bc > 1e-6 && ca > 1e-6 && area2 > 1e-9) {
        kappa_[i] = 2.0 * area2 / (ab * bc * ca);
      }
    }
  }

  rebuildRefVelocity();
  rebuildSpeedLimits();
}

void NmpcController::rebuildRefVelocity()
{
  const size_t n = path_.points.size();
  ref_v_.assign(n, 0.0);
  has_velocity_profile_ = false;

  // 1) path-level reference speed (planner / parameterizer).  Zero means
  //    "unspecified" -> cruise at max_vx_ (computed lazily in pathSpeedAt).
  bool any = false;
  for (size_t i = 0; i < n; ++i) {
    const double v = path_.points[i].velocity_x;
    if (std::isfinite(v) && std::fabs(v) >= 0.05) {
      ref_v_[i] = v;
      any = true;
    }
  }
  if (any) {
    has_velocity_profile_ = true;
    // Forward-fill gaps (planners often only stamp some points), then backfill
    // the leading gap with the first stamped value.
    double last = 0.0;
    bool seeded = false;
    for (size_t i = 0; i < n; ++i) {
      if (std::fabs(ref_v_[i]) >= 0.05) {
        last = ref_v_[i];
        seeded = true;
      } else if (seeded) {
        ref_v_[i] = last;
      }
    }
    for (size_t i = 0; i < n; ++i) {
      if (std::fabs(ref_v_[i]) >= 0.05) {
        const double first = ref_v_[i];
        for (size_t j = 0; j < i; ++j) { ref_v_[j] = first; }
        break;
      }
    }
  }

  // 2) Timed trajectory wins when present: map v(s) onto the path by arc
  //    length (sizes need not match; setPath() re-samples).
  if (traj_.valid && traj_.points.size() >= 2 && n >= 2 && s_total_ > 1e-6) {
    const auto & tp = traj_.points;
    const double ts_total = tp.back().s;
    if (ts_total > 1e-6) {
      const double scale = ts_total / s_total_;
      size_t k = 0;
      for (size_t j = 0; j < n; ++j) {
        const double ts = s_[j] * scale;
        while (k + 1 < tp.size() && tp[k + 1].s < ts) { ++k; }
        if (k + 1 < tp.size()) {
          const double ds = tp[k + 1].s - tp[k].s;
          const double a = ds > 1e-9 ?
            std::clamp((ts - tp[k].s) / ds, 0.0, 1.0) : 0.0;
          ref_v_[j] = tp[k].v + a * (tp[k + 1].v - tp[k].v);
        } else {
          ref_v_[j] = tp.back().v;
        }
      }
      has_velocity_profile_ = true;
    }
  }
}

void NmpcController::rebuildSpeedLimits()
{
  const size_t n = path_.points.size();
  const double vmax = max_vx_ > 0.05 ? max_vx_ : 0.5;
  v_curve_.assign(n, vmax);
  if (n < 3) { return; }

  // Leave ~40% angular-velocity headroom: v <= 0.60 * w_max / kappa.
  const double wcap = max_vw_ > 0.05 ? max_vw_ : 0.5;
  for (size_t i = 0; i < n; ++i) {
    if (kappa_[i] > 1e-3) {
      v_curve_[i] = std::min(v_curve_[i], 0.60 * wcap / kappa_[i]);
    }
  }
  // Backward braking reachability: limits must be decelerable in time.
  const double a_brake = std::max(0.1, 0.8 * max_ax_);
  for (size_t i = n - 1; i-- > 0;) {
    const double ds = std::max(1e-4, s_[i + 1] - s_[i]);
    const double reach = std::sqrt(
      v_curve_[i + 1] * v_curve_[i + 1] + 2.0 * a_brake * ds);
    v_curve_[i] = std::min(v_curve_[i], reach);
  }
}

size_t NmpcController::nearestPathIndex(
  const core::Pose2D & pose, size_t begin, size_t end) const
{
  const size_t n = path_.points.size();
  if (n == 0) { return 0; }
  begin = std::min(begin, n - 1);
  end = std::max(begin + 1, std::min(end, n));
  size_t best = begin;
  double best_d2 = std::numeric_limits<double>::max();
  for (size_t i = begin; i < end; ++i) {
    const double dx = path_.points[i].pose.x - pose.x;
    const double dy = path_.points[i].pose.y - pose.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      best = i;
    }
  }
  return best;
}

size_t NmpcController::pathWindowEnd(size_t begin, double max_dist) const
{
  const size_t n = path_.points.size();
  if (n == 0) { return 0; }
  begin = std::min(begin, n - 1);
  size_t end = begin + 1;
  double acc = 0.0;
  while (end < n && acc < max_dist) {
    acc += std::hypot(
      path_.points[end].pose.x - path_.points[end - 1].pose.x,
      path_.points[end].pose.y - path_.points[end - 1].pose.y);
    ++end;
  }
  return end;
}

void NmpcController::updateProgress(const core::Pose2D & pose)
{
  const size_t n = path_.points.size();
  if (n < 2) {
    idx_ = 0;
    s_cur_ = 0.0;
    return;
  }

  if (!has_last_progress_) {
    // First cycle on a fresh path: allow a mid-path start, but do not scan the
    // whole path (a returning coverage endpoint can be spatially close).
    idx_ = nearestPathIndex(pose, 0, pathWindowEnd(0, cfg_.nmpc_contouring ? 0.35 : 1.5));
  } else {
    const double moved = pose.distanceTo(last_progress_pose_);
    const double window = std::clamp(moved * 2.5 + 0.08, 0.12, 0.60);
    const size_t begin = idx_ > 2 ? idx_ - 2 : 0;
    const size_t end = pathWindowEnd(idx_, window);
    idx_ = std::max(idx_, nearestPathIndex(pose, begin, end));
  }
  idx_ = std::min(idx_, n - 1);
  s_cur_ = s_.empty() ? 0.0 : s_[idx_];

  last_progress_pose_ = pose;
  has_last_progress_ = true;
}

double NmpcController::pathSpeedAt(size_t index) const
{
  if (!has_velocity_profile_ || ref_v_.empty()) { return max_vx_; }
  return ref_v_[std::min(index, ref_v_.size() - 1)];
}

double NmpcController::speedCapAt(size_t index) const
{
  if (v_curve_.empty()) { return max_vx_; }
  return v_curve_[std::min(index, v_curve_.size() - 1)];
}

void NmpcController::refAt(double s, NmpcReference * out) const
{
  const size_t n = path_.points.size();
  *out = NmpcReference();
  if (n == 0) { return; }
  if (n == 1 || s_total_ <= 1e-9) {
    const auto & p = path_.points.front().pose;
    out->x = p.x;
    out->y = p.y;
    out->theta = p.theta;
    out->v = pathSpeedAt(0);
    out->v_limit = speedCapAt(0);
    return;
  }

  size_t i0 = 0;
  size_t i1 = 0;
  double t = 0.0;
  if (s <= 0.0) {
    i0 = i1 = 0;
  } else if (s >= s_total_) {
    i0 = i1 = n - 1;
  } else {
    const auto it = std::lower_bound(s_.begin(), s_.end(), s);
    i1 = static_cast<size_t>(it - s_.begin());
    i1 = std::min(i1, n - 1);
    i0 = i1 > 0 ? i1 - 1 : 0;
    const double ds = s_[i1] - s_[i0];
    t = ds > 1e-9 ? std::clamp((s - s_[i0]) / ds, 0.0, 1.0) : 0.0;
  }

  const auto & p0 = path_.points[i0].pose;
  const auto & p1 = path_.points[i1].pose;
  out->x = p0.x + t * (p1.x - p0.x);
  out->y = p0.y + t * (p1.y - p0.y);
  out->theta = normAngle(p0.theta + t * normAngle(p1.theta - p0.theta));
  out->v = pathSpeedAt(i0) + t * (pathSpeedAt(i1) - pathSpeedAt(i0));
  out->v_limit = std::min(speedCapAt(i0), speedCapAt(i1));
}

bool NmpcController::obstacleAhead(const core::Pose2D & pose) const
{
  if (obstacles_.empty()) { return false; }
  const double c = std::cos(pose.theta);
  const double s = std::sin(pose.theta);
  for (const auto & ob : obstacles_) {
    const double dx = ob.x - pose.x;
    const double dy = ob.y - pose.y;
    const double along = dx * c + dy * s;
    const double lateral = -dx * s + dy * c;
    const double surface = std::hypot(dx, dy) - std::max(0.0, ob.radius);
    if (along <= 0.0) { continue; }
    if (surface > params_.obstacle_dist) { continue; }
    // Corridor roughly as wide as the obstacle plus one robot half-width.
    if (std::fabs(lateral) > std::max(0.0, ob.radius) + 0.30) { continue; }
    return true;
  }
  return false;
}

bool NmpcController::footprintCollides(double x, double y, double theta) const
{
  if (!has_local_costmap_ || local_costmap_.data.empty()) { return false; }
  const auto & info = local_costmap_.info;
  const double res = info.resolution;
  const int gw = static_cast<int>(info.width);
  const int gh = static_cast<int>(info.height);
  const double ox = info.origin.position.x;
  const double oy = info.origin.position.y;
  if (res <= 1e-6 || gw <= 0 || gh <= 0) { return false; }

  const double c = std::cos(theta);
  const double s = std::sin(theta);
  auto lethalAt = [&](double wx, double wy) {
      const int gx = static_cast<int>(std::floor((wx - ox) / res));
      const int gy = static_cast<int>(std::floor((wy - oy) / res));
      if (gx < 0 || gy < 0 || gx >= gw || gy >= gh) { return false; }
      // Unknown (-1) is not a hard obstacle here (it would freeze the car at
      // the edge of a sparse local map); only real lethal cells block.
      return local_costmap_.data[static_cast<size_t>(gy) * gw + gx] >= 100;
    };

  if (footprint_samples_.empty()) {
    return lethalAt(x, y);
  }
  for (const auto & q : footprint_samples_) {
    const double wx = x + c * q.first - s * q.second;
    const double wy = y + s * q.first + c * q.second;
    if (lethalAt(wx, wy)) { return true; }
  }
  return false;
}

bool NmpcController::costmapAhead(const core::Pose2D & pose) const
{
  if (!has_local_costmap_ || local_costmap_.data.empty()) { return false; }
  const double c = std::cos(pose.theta);
  const double s = std::sin(pose.theta);
  const double max_d = std::max(0.10, params_.obstacle_dist);
  for (double d = 0.05; d <= max_d + 1e-9; d += 0.05) {
    if (footprintCollides(pose.x + c * d, pose.y + s * d, pose.theta)) {
      return true;
    }
  }
  return false;
}

bool NmpcController::costmapArcBlocked(
  const core::Pose2D & pose, double v, double w) const
{
  if (!has_local_costmap_ || local_costmap_.data.empty()) { return false; }
  // Check the moving footprint on a short arc (~0.6 s) so a corner does not
  // clip a wall while turning.  The current pose itself is not checked (a
  // slightly noisy cell under the robot must not latch the controller off).
  double px = pose.x;
  double py = pose.y;
  double theta = pose.theta;
  const double dt = 0.10;
  for (int k = 0; k < 6; ++k) {
    px += v * std::cos(theta) * dt;
    py += v * std::sin(theta) * dt;
    theta = normAngle(theta + w * dt);
    if (footprintCollides(px, py, theta)) { return true; }
  }
  return false;
}

// Direct shooting with move blocking. Every candidate integrates both the
// axle and the virtual station. Only the observed pose can advance s_cur_.
bool NmpcController::solveJoint(const core::Pose2D & pose, double v0, double w0,
                                double * a0, double * alpha0)
{
  const auto started = std::chrono::steady_clock::now();
  const int n = params_.horizon;
  const double dt = dt_;
  auto expired = [&] {
    return cfg_.nmpc_budget_ms > 0 && std::chrono::duration<double,std::milli>(
      std::chrono::steady_clock::now()-started).count() > cfg_.nmpc_budget_ms;
  };
  NmpcParams weights = params_;
  weights.lag_weight = std::max(1., weights.weight_path);
  const double progress_weight = std::max(1., weights.weight_velocity);
  auto cap = [&](const NmpcReference & r, double s) {
    return std::min({max_vx_, std::fabs(r.v), r.v_limit,
                     .5*std::max(0.,s_total_-s)});
  };
  NmpcReference start;
  refAt(s_cur_, &start);
  const double desired = cap(start,s_cur_);
  std::vector<Control> best(n);
  if (warm_start_ && static_cast<int>(u_seq_.size()) == n) {
    for (int k=0; k<n; ++k) best[k] = u_seq_[std::min(n-1,k+1)];
  } else {
    const double curvature = idx_ < kappa_.size() ? kappa_[idx_] : 0.;
    for (auto & u : best) {
      u.a = std::clamp((std::copysign(desired,start.v)-v0)/(n*dt), -max_ax_, max_ax_);
      u.alpha = std::clamp((desired*curvature-w0)/(n*dt), -max_aw_, max_aw_);
      u.progress_speed = desired;
    }
  }
  auto rollout = [&](const std::vector<Control> & seq, double * first) {
    Vec5 x;
    x << pose.x,pose.y,normAngle(pose.theta),v0,w0,last_a_,last_alpha_;
    double station = s_cur_, speed = std::fabs(v0), cost = 0.;
    NmpcReference ref = start;
    for (int k=0; k<n; ++k) {
      const auto & u = seq[k];
      const double target = cap(ref,station);
      const double next = std::min(target,std::clamp(u.progress_speed,
        std::max(0.,speed-max_ax_*dt),speed+max_ax_*dt));
      if (!k && first) *first = next;
      station = std::min(s_total_,station+dt*next);
      refAt(station,&ref);
      auto tracking = ref;
      tracking.v = std::copysign(next,ref.v);
      const Vec2 input(u.a,u.alpha);
      Vec5 predicted;
      dynamics(x,input,dt,max_vx_,max_vw_,&predicted);
      // Apply the command for the first interval, as in the output arc check.
      predicted[0] += dt*(predicted[3]-x[3])*std::cos(x[2]);
      predicted[1] += dt*(predicted[3]-x[3])*std::sin(x[2]);
      predicted[2] = normAngle(x[2]+dt*predicted[4]);
      predicted[5] = x[5];
      predicted[6] = x[6];
      cost += stageCost(predicted,input,x[5],tracking,weights,obstacles_,nullptr);
      cost += progress_weight*((target-next)*(target-next) + .25*(speed-next)*(speed-next));
      speed = next;
      x = predicted;
      x[5] = u.a;
      x[6] = u.alpha;
    }
    return cost + terminalCost(x,ref,weights,nullptr);
  };
  double value = rollout(best,nullptr);
  // Overlap triangular control increments so shifting the horizon does not
  // inject a whole block's acceleration change into a single wheel sample.
  // Coupled acceleration/progress probes also allow departure from rest.
  const int block = (n+4)/5;
  for (int it=0; it<params_.iterations; ++it) {
    const double step = std::ldexp(1.,-it);
    for (int j=0; j<n; j+=block) {
      for (int axis=0; axis<4; ++axis) {
        if (expired()) return false;
        const auto base = best;
        const double center = value;
        auto probe = [&](double sign) {
          auto candidate = base;
          for (int k=j; k<std::min(n,j+2*block-1); ++k) {
            const double delta = sign*step*(1.-std::fabs(k-j+1.-block)/block);
            auto & u = candidate[k];
            if (axis==0 || axis==3)
              u.a = std::clamp(u.a + delta*max_ax_,-max_ax_,max_ax_);
            if (axis==1)
              u.alpha = std::clamp(u.alpha + delta*max_aw_,-max_aw_,max_aw_);
            if (axis>=2)
              u.progress_speed = std::clamp(u.progress_speed + delta*max_vx_,0.,max_vx_);
          }
          const double score = rollout(candidate,nullptr);
          if (score < value) { value = score; best.swap(candidate); }
          return score;
        };
        const double minus=probe(-1.), plus=probe(1.);
        // Refine between the probes. Coarse discrete steps alone leave the
        // steering stuck inside a dead band and cause wheel jerk at its edge.
        const double curvature = plus+minus-2*center;
        if (curvature>1e-9 && std::isfinite(curvature)) {
          const double optimum = .5*(minus-plus)/curvature;
          if (std::fabs(optimum)<1. && std::fabs(optimum)>1e-6) probe(optimum);
        }
      }
    }
  }
  if (!std::isfinite(value) || expired()) return false;
  double first = 0;
  last_cost_ = rollout(best,&first);
  rate_ = desired > 0 ? first/desired : 0.;
  *a0 = best.front().a;
  *alpha0 = best.front().alpha;
  u_seq_.swap(best);
  return true;
}

bool NmpcController::solve(
  double px, double py, double theta, double v0, double w0,
  double * a0, double * alpha0)
{
  const size_t n = path_.points.size();
  if (n < 2) { return false; }

  const int N = std::max(1, params_.horizon);
  const int iters = std::max(1, params_.iterations);
  const double dt = dt_;
  const double vmax = std::max(0.05, max_vx_);
  const double wmax = std::max(0.05, max_vw_);
  const double amax = std::max(0.01, max_ax_);
  const double almax = std::max(0.01, max_aw_);

  // ---- reference horizon ------------------------------------------------
  const double rem = std::max(0.0, s_total_ - s_cur_);
  // Terminal approach: keep the last metre slow enough that the hard stop at
  // the goal (return 0 once inside goal_tolerance) is within the acceleration
  // budget.  0.5*rem gives <= 0.05 m/s at a 0.10 m goal tolerance.
  const double stop_cap = std::min(
    0.5 * rem,
    std::sqrt(std::max(0.0, 2.0 * 0.9 * amax * rem)));
  double base_v = has_velocity_profile_ ? pathSpeedAt(idx_) : vmax;
  base_v = std::clamp(base_v, -vmax, vmax);
  double vmag = std::min(std::fabs(base_v), speedCapAt(idx_));
  vmag = std::min(vmag, stop_cap);

  std::vector<NmpcReference> refs(static_cast<size_t>(N + 1));
  // Alternate the virtual progress subproblem with the physical iLQR
  // subproblem. Predict from the shifted warm start, then solve each scalar
  // bounded quadratic in travel distance. Never advance the measured cursor.
  Vec5 prediction = (Vec5() << px, py, normAngle(theta), v0, w0, last_a_, last_alpha_).finished();
  double station = s_cur_;
  double previous_speed = std::fabs(v0);
  for (int k = 0; k <= N; ++k) {
    const double ds = std::max(vmag*dt, std::min(0.05, 0.5*amax*dt*dt));
    double s = s_cur_ + rate_*ds*static_cast<double>(k+1);
    double local_rate = rate_;
    if (cfg_.nmpc_continuous_progress) {
      NmpcReference anchor;
      refAt(station, &anchor);
      Control u{};
      if (warm_start_ && static_cast<int>(u_seq_.size()) == N)
        u = u_seq_[std::min(k+1,N-1)];
      Vec5 predicted;
      dynamics(prediction, Vec2(u.a,u.alpha), dt, vmax, wmax, &predicted);
      prediction = predicted;
      const double direction = anchor.v < 0 ? -1. : 1.;
      const double lag = direction*((prediction[0]-anchor.x)*std::cos(anchor.theta) +
                                    (prediction[1]-anchor.y)*std::sin(anchor.theta));
      // Squared lag, lost progress and speed change with weights 2:2:1.
      const double free_speed = (2*lag/dt + 2*ds/dt + previous_speed)/5;
      const double cap = std::min({vmax, anchor.v_limit, stop_cap, ds/dt,
                                   previous_speed+amax*dt, (s_total_-station)/dt});
      const double speed = std::max(0.,std::min(cap,
        std::max(previous_speed-amax*dt,free_speed)));
      station = std::min(s_total_,station+speed*dt);
      s = station;
      previous_speed = speed;
      local_rate = speed*dt/ds;
      if (!k) rate_ = local_rate;
    }
    NmpcReference & ref = refs[static_cast<size_t>(k)];
    refAt(s, &ref);
    const double sign = ref.v < 0.0 ? -1.0 : 1.0;
    const double mag = std::min(std::fabs(ref.v), ref.v_limit);
    ref.v = sign * local_rate * std::min(mag, stop_cap);
  }

  // ---- warm start / feed-forward seed -----------------------------------
  if (static_cast<int>(u_seq_.size()) != N) {
    u_seq_.assign(static_cast<size_t>(N), Control{});
    warm_start_ = false;
  } else if (warm_start_ && N > 1) {
    for (int k = 0; k + 1 < N; ++k) {
      u_seq_[static_cast<size_t>(k)] = u_seq_[static_cast<size_t>(k + 1)];
    }
  }
  if (!warm_start_) {
    const double a_ff = std::clamp((refs[0].v - v0) / dt, -amax, amax);
    const double kappa = idx_ < kappa_.size() ? kappa_[idx_] : 0.0;
    const double w_des = std::clamp(vmag * kappa, -wmax, wmax);
    const double al_ff = std::clamp((w_des - w0) / dt, -almax, almax);
    for (auto & u : u_seq_) {
      u.a = a_ff;
      u.alpha = al_ff;
    }
    warm_start_ = true;
  }

  std::vector<Control> us = u_seq_;

  // ---- iLQR -------------------------------------------------------------
  std::vector<Vec5> xs(static_cast<size_t>(N + 1));
  const Vec5 x_start = (Vec5() << px, py, normAngle(theta), v0, w0, last_a_, last_alpha_).finished();
  double cost = std::numeric_limits<double>::infinity();
  bool have_solution = false;
  std::vector<Control> best_us;
  double best_cost = std::numeric_limits<double>::infinity();

  for (int iter = 0; iter < iters; ++iter) {
    // Rollout + cost.
    xs[0] = x_start;
    double a_prev = last_a_;
    bool finite = true;
    cost = 0.0;
    for (int k = 0; k < N; ++k) {
      const Vec2 u(us[static_cast<size_t>(k)].a, us[static_cast<size_t>(k)].alpha);
      cost += stageCost(
        xs[static_cast<size_t>(k)], u, a_prev, refs[static_cast<size_t>(k)],
        params_, obstacles_, nullptr);
      a_prev = us[static_cast<size_t>(k)].a;
      dynamics(
        xs[static_cast<size_t>(k)], u, dt, vmax, wmax,
        &xs[static_cast<size_t>(k + 1)]);
      if (!std::isfinite(cost)) { finite = false; break; }
    }
    if (!finite) { return false; }
    cost += terminalCost(xs[static_cast<size_t>(N)], refs[static_cast<size_t>(N)],
                         params_, nullptr);
    if (!std::isfinite(cost)) { return false; }

    if (cost < best_cost) {
      best_cost = cost;
      best_us = us;
      have_solution = true;
    }

    // Backward Riccati recursion.
    Vec5 Vx = Vec5::Zero();
    Mat5 Vxx = Mat5::Zero();
    {
      Derivs td;
      terminalCost(xs[static_cast<size_t>(N)], refs[static_cast<size_t>(N)],
                   params_, &td);
      Vx = td.lx;
      Vxx = td.lxx;
    }

    Vec2Alloc kff(static_cast<size_t>(N), Vec2::Zero());
    Mat52Alloc Kff(static_cast<size_t>(N), Mat52::Zero());
    bool bwd_ok = true;
    for (int k = N - 1; k >= 0; --k) {
      Mat5 A;
      Mat25 B;
      jacobians(xs[static_cast<size_t>(k)], dt, &A, &B);

      Derivs d;
      const Vec2 u(us[static_cast<size_t>(k)].a, us[static_cast<size_t>(k)].alpha);
      const double a_prev = k > 0 ? us[static_cast<size_t>(k - 1)].a : last_a_;
      stageCost(
        xs[static_cast<size_t>(k)], u, a_prev, refs[static_cast<size_t>(k)],
        params_, obstacles_, &d);

      const Mat5 Qxx = d.lxx + A.transpose() * Vxx * A;
      const Vec5 Qx = d.lx + A.transpose() * Vx;
      const Vec2 Qu = d.lu + B.transpose() * Vx;
      Mat2 Quu = d.luu + B.transpose() * Vxx * B;
      const Mat52 Qux = d.lxu + B.transpose() * Vxx * A;

      // Levenberg-Marquardt style regularisation keeps Quu invertible even
      // when the cost Hessian is only positive semi-definite.
      Quu(0, 0) += 1e-4;
      Quu(1, 1) += 1e-4;
      const double det = Quu(0, 0) * Quu(1, 1) - Quu(0, 1) * Quu(1, 0);
      if (!std::isfinite(det) || det <= 1e-9) {
        bwd_ok = false;
        break;
      }
      Mat2 inv;
      inv(0, 0) = Quu(1, 1) / det;
      inv(0, 1) = -Quu(0, 1) / det;
      inv(1, 0) = -Quu(1, 0) / det;
      inv(1, 1) = Quu(0, 0) / det;

      kff[static_cast<size_t>(k)] = -(inv * Qu);
      Kff[static_cast<size_t>(k)] = -(inv * Qux);
      if (!kff[static_cast<size_t>(k)].allFinite() ||
        !Kff[static_cast<size_t>(k)].allFinite())
      {
        bwd_ok = false;
        break;
      }

      Vx = Qx + Qux.transpose() * kff[static_cast<size_t>(k)];
      Vxx = Qxx + Qux.transpose() * Kff[static_cast<size_t>(k)];
      Vxx = (0.5 * (Vxx + Vxx.transpose())).eval();
      if (!Vx.allFinite() || !Vxx.allFinite()) {
        bwd_ok = false;
        break;
      }
    }
    if (!bwd_ok) { break; }

    // Forward line search (3 candidates).
    constexpr std::array<double, 3> kAlphas{1.0, 0.5, 0.25};
    double ls_best_cost = std::numeric_limits<double>::infinity();
    std::vector<Vec5> ls_best_xs;
    std::vector<Control> ls_best_us;
    for (const double alpha : kAlphas) {
      std::vector<Vec5> xt(static_cast<size_t>(N + 1));
      std::vector<Control> ut(static_cast<size_t>(N));
      xt[0] = x_start;
      double c = 0.0;
      double ap = last_a_;
      bool ok = true;
      for (int k = 0; k < N; ++k) {
        const Vec2 du =
          alpha * kff[static_cast<size_t>(k)] +
          Kff[static_cast<size_t>(k)] * (xt[static_cast<size_t>(k)] - xs[static_cast<size_t>(k)]);
        const double na = std::clamp(
          us[static_cast<size_t>(k)].a + du[0], -amax, amax);
        const double nal = std::clamp(
          us[static_cast<size_t>(k)].alpha + du[1], -almax, almax);
        const Vec2 un(na, nal);
        ut[static_cast<size_t>(k)] = Control{na, nal};

        c += stageCost(
          xt[static_cast<size_t>(k)], un, ap, refs[static_cast<size_t>(k)],
          params_, obstacles_, nullptr);
        ap = na;
        dynamics(xt[static_cast<size_t>(k)], un, dt, vmax, wmax,
                 &xt[static_cast<size_t>(k + 1)]);
        if (!std::isfinite(c)) { ok = false; break; }
      }
      if (!ok) { continue; }
      c += terminalCost(xt[static_cast<size_t>(N)], refs[static_cast<size_t>(N)],
                        params_, nullptr);
      if (std::isfinite(c) && c < ls_best_cost) {
        ls_best_cost = c;
        ls_best_xs = std::move(xt);
        ls_best_us = std::move(ut);
      }
    }
    if (!std::isfinite(ls_best_cost) || ls_best_xs.empty()) { break; }

    // Reject a step that increases the cost (linearisation too poor).
    if (ls_best_cost > cost * 1.001 + 1e-9) { break; }

    xs = std::move(ls_best_xs);
    us = std::move(ls_best_us);
    cost = ls_best_cost;
    if (cost < best_cost) {
      best_cost = cost;
      best_us = us;
      have_solution = true;
    }
  }

  if (!have_solution || best_us.empty()) { return false; }
  if (!std::isfinite(best_us[0].a) || !std::isfinite(best_us[0].alpha)) {
    return false;
  }

  u_seq_ = best_us;
  last_cost_ = best_cost;
  *a0 = best_us[0].a;
  *alpha0 = best_us[0].alpha;
  return std::isfinite(*a0) && std::isfinite(*alpha0);
}

core::VelocityCommand NmpcController::computeVelocityCommand(
  const core::Pose2D & current_pose, const core::VelocityCommand & current_velocity)
{
  const auto t0 = std::chrono::steady_clock::now();
  last_solve_ms_ = 0.0;
  hard_stop_ = true;

  if (!initialized_ || path_.points.size() < 2) { return {0.0, 0.0, 0.0}; }
  if (!std::isfinite(current_pose.x) || !std::isfinite(current_pose.y) ||
    !std::isfinite(current_pose.theta))
  {
    return {0.0, 0.0, 0.0};
  }

  updateProgress(current_pose);

  const auto & goal = path_.points.back().pose;
  const double goal_dist = std::hypot(goal.x - current_pose.x, goal.y - current_pose.y);
  if (idx_ + 3 >= path_.points.size() && goal_dist < goal_tol_) {
    last_output_v_ = 0.0;
    last_output_w_ = 0.0;
    last_a_ = 0.0;
    last_alpha_ = 0.0;
    return {0.0, 0.0, 0.0};
  }

  // A measured stall must not be replaced by an old positive command.
  const double v0 = current_velocity.linear_x, w0 = current_velocity.angular_z;
  if (!std::isfinite(v0) || !std::isfinite(w0) ||
      obstacleAhead(current_pose) || costmapAhead(current_pose)) {
    warm_start_ = false;
    return {};

  }

  // Finite-set contouring MPC. Each progress candidate starts from the same
  // warm start; only the best feasible prediction survives. Real progress
  // always comes from updateProgress(), never from a virtual trajectory.
  double a0 = 0, alpha0 = 0;
  const auto seed = u_seq_;
  const bool seeded = warm_start_;
  double best = std::numeric_limits<double>::infinity(), best_rate = 1;
  std::vector<Control> winner;
  const double delta = std::min(0.1, dt_*0.5);
  const double rates[] = {selected_rate_, std::min(1., selected_rate_+delta),
                          std::max(.5, selected_rate_-delta)};
  const bool discrete = !cfg_.nmpc_joint_progress && cfg_.nmpc_contouring && !cfg_.nmpc_continuous_progress;
  for (int i=0; i<(discrete ? 3 : 1); ++i) {
    const double rate = discrete ? rates[i] : 1.;
    if (i && rate == rates[0]) continue;
    rate_ = rate;
    warm_start_ = seeded;
    u_seq_ = seed;
    double a, alpha;
    const bool solved = cfg_.nmpc_joint_progress
      ? solveJoint(current_pose,v0,w0,&a,&alpha)
      : solve(current_pose.x, current_pose.y, current_pose.theta, v0, w0, &a, &alpha);
    if (!solved)
      continue;
    const double score = last_cost_ + params_.horizon * (
        0.25*params_.weight_velocity*(1-rate)*(1-rate) +
        0.05*(rate-selected_rate_)*(rate-selected_rate_));
    if (score < best) {
      best = score;
      winner = u_seq_;
      best_rate = rate_;
      a0 = a;
      alpha0 = alpha;
    }
  }
  last_solve_ms_ = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now()-t0).count();
  if (winner.empty() || (cfg_.nmpc_budget_ms > 0 && last_solve_ms_ > cfg_.nmpc_budget_ms)) {
    warm_start_ = false;
    return {};
  }
  u_seq_ = std::move(winner);
  warm_start_ = true;
  selected_rate_ = best_rate;
  last_cost_ = best;

  double v_cmd = std::clamp(v0 + a0 * dt_, -max_vx_, max_vx_);
  double w_cmd = std::clamp(w0 + alpha0 * dt_, -max_vw_, max_vw_);
  if (cfg_.max_linear_velocity > 0.0) {
    v_cmd = std::clamp(v_cmd, -cfg_.max_linear_velocity, cfg_.max_linear_velocity);
  }
  if (cfg_.max_angular_velocity > 0.0) {
    w_cmd = std::clamp(w_cmd, -cfg_.max_angular_velocity, cfg_.max_angular_velocity);
  }
  if (!std::isfinite(v_cmd) || !std::isfinite(w_cmd)) {
    return {0.0, 0.0, 0.0};
  }

  // Moving-footprint check on the command arc: stop before a corner clips a
  // lethal cell (supportsFootprint() tells the node to send the raw layer).
  if (costmapArcBlocked(current_pose, v_cmd, w_cmd)) {
    warm_start_ = false;
    return {};
  }
  hard_stop_ = false;

  last_output_v_ = v_cmd;
  last_output_w_ = w_cmd;
  last_a_ = a0;
  last_alpha_ = alpha0;
  last_solve_ms_ = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - t0).count();
  return {v_cmd, 0.0, w_cmd};
}

bool NmpcController::isGoalReached(const core::Pose2D & pose) const
{
  if (path_.points.size() < 2) { return false; }
  if (idx_ + 3 < path_.points.size()) { return false; }
  const auto & goal = path_.points.back().pose;
  return std::hypot(goal.x - pose.x, goal.y - pose.y) < goal_tol_;
}

size_t NmpcController::getCurrentWaypointIndex() const { return idx_; }

double NmpcController::getProgress() const
{
  if (path_.points.size() < 2 || s_total_ <= 1e-9) {
    return path_.points.empty() ? 1.0 : 0.0;
  }
  return std::clamp(s_cur_ / s_total_, 0.0, 1.0);
}

void NmpcController::appliedCommand(const core::VelocityCommand & cmd, double dt)
{
  if (!(dt > 1e-4)) return;
  last_a_ = std::clamp((cmd.linear_x-applied_v_)/dt, -max_ax_, max_ax_);
  last_alpha_ = std::clamp((cmd.angular_z-applied_w_)/dt, -max_aw_, max_aw_);
  applied_v_ = cmd.linear_x;
  applied_w_ = cmd.angular_z;
  if (std::fabs(applied_v_) + std::fabs(applied_w_) < 1e-6) warm_start_ = false;
}

void NmpcController::reset()
{
  path_ = core::Path();
  traj_ = core::TimedTrajectory();
  s_.clear();
  kappa_.clear();
  v_curve_.clear();
  ref_v_.clear();
  s_total_ = 0.0;
  has_velocity_profile_ = false;
  idx_ = 0;
  s_cur_ = 0.0;
  has_last_progress_ = false;
  u_seq_.clear();
  warm_start_ = false;
  last_output_v_ = 0.0;
  last_output_w_ = 0.0;
  last_a_ = 0.0;
  last_alpha_ = 0.0;
  last_cost_ = 0.0;
  last_solve_ms_ = 0.0;
  hard_stop_ = false;
  applied_v_ = applied_w_ = 0;
  rate_ = selected_rate_ = 1;
}

void NmpcController::setVelocityLimit(double linear_x, double angular_z)
{
  if (linear_x > 0.0) { max_vx_ = linear_x; }
  if (angular_z > 0.0) { max_vw_ = angular_z; }
  if (!v_curve_.empty()) { rebuildSpeedLimits(); }
}

std::string NmpcController::getName() const { return name_; }

std::string NmpcController::getVersion() const { return "1.0.0"; }

void NmpcController::setObstacles(const core::ObstacleArray & obstacles)
{
  obstacles_ = obstacles;
}

void NmpcController::setLocalCostmap(const core::CostmapGrid & costmap)
{
  local_costmap_ = costmap;
  has_local_costmap_ = !local_costmap_.data.empty() &&
    local_costmap_.info.width > 0 && local_costmap_.info.height > 0 &&
    local_costmap_.info.resolution > 0.0;
}

std::string NmpcController::getDiagnostics() const
{
  char buf[320];
  std::snprintf(
    buf, sizeof(buf),
    "controller=nmpc out_v=%.3f out_w=%.3f idx=%zu/%zu s=%.2f/%.2f "
    "cost=%.3f solve_ms=%.3f progress_rate=%.2f joint=%d",
    last_output_v_, last_output_w_, idx_, path_.points.size(),
    s_cur_, s_total_, last_cost_, last_solve_ms_, selected_rate_,int(cfg_.nmpc_joint_progress));
  return std::string(buf);
}

}  // namespace controllers
}  // namespace rosiwit_navigation
