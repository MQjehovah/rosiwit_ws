#ifndef ROSIWIT_NAVIGATION__NAV_CORE__EDGE_CLEANING_HPP_
#define ROSIWIT_NAVIGATION__NAV_CORE__EDGE_CLEANING_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation
{
namespace core
{

struct EdgeCleaningConfig
{
  double target_gap = 0.05;          // desired tool/body gap to wall (m)
  bool predictive = false;
  double tool_x = 0, tool_y = 0, tool_radius = 0;
  double min_clearance = 0.0;
  std::vector<std::pair<double, double>> body;
  double lookahead_time = 1.2;       // feedforward window (s)
  double min_support = 0.20;         // minimum fitted wall support length (m)
  double max_residual = 0.05;        // maximum RMS line residual (m)
  double min_confidence = 0.35;      // observation confidence to update model
  double lost_timeout = 0.40;        // lose wall after this time without valid fit
  double k_gap = 1.2;                // gap -> desired heading gain
  double k_heading = 1.8;            // heading -> omega gain
  double max_heading_correction = 0.55;
  double max_linear = 0.30;
  double max_angular = 0.60;
};

struct EdgeLine
{
  double tangent_x = 1.0;
  double tangent_y = 0.0;
  double normal_x = 0.0;             // unit normal from wall toward robot
  double normal_y = -1.0;
  double offset = 0.0;               // n . wall_point (m)
  double gap = 0.0;                  // distance from robot origin to wall along n (m)
  double support = 0.0;              // fitted wall extent along tangent (m)
  double residual = 0.0;             // RMS fit residual (m)
  double confidence = 0.0;           // 0..1
  bool valid = false;
};

struct EdgeCleaningState
{
  bool tracking = false;
  bool lost = true;
  double confidence = 0.0;
  double gap = 0.0;
  double last_valid_time = -1e9;
  EdgeLine line;
  std::string reason = "no_observation";
};

struct EdgeCleaningCommand
{
  VelocityCommand command;
  bool tracking = false;
  bool lost = true;
  double gap = 0.0;
  double confidence = 0.0;
  std::string reason = "no_observation";
};

/// Fit a local wall line from points expressed in the robot/base frame.
/// side = +1 for a wall on the left, -1 for a wall on the right.
inline bool fitEdgeLine(const std::vector<std::pair<double, double>> & points,
                        int side, const EdgeCleaningConfig & cfg, EdgeLine & out)
{
  out = EdgeLine();
  const int s = side >= 0 ? 1 : -1;
  if (points.size() < 3) return false;
  double mx = 0.0, my = 0.0;
  for (const auto & p : points) {
    if (!std::isfinite(p.first) || !std::isfinite(p.second)) return false;
    mx += p.first;
    my += p.second;
  }
  const double inv = 1.0 / static_cast<double>(points.size());
  mx *= inv;
  my *= inv;
  // Reject observations on the wrong side of the robot.
  if ((s > 0 && my <= 0.0) || (s < 0 && my >= 0.0)) return false;
  double cxx = 0.0, cxy = 0.0, cyy = 0.0;
  for (const auto & p : points) {
    const double dx = p.first - mx, dy = p.second - my;
    cxx += dx * dx; cxy += dx * dy; cyy += dy * dy;
  }
  // Principal direction of wall points.
  const double theta = 0.5 * std::atan2(2.0 * cxy, cxx - cyy);
  double tx = std::cos(theta), ty = std::sin(theta);
  if (tx < 0.0) { tx = -tx; ty = -ty; }
  // Left normal of tangent, then choose normal from wall toward robot.
  double nx = -ty, ny = tx;
  if ((-mx) * nx + (-my) * ny < 0.0) { nx = -nx; ny = -ny; }
  // Force normal to point from the wall side toward robot center (side aware).
  // For a left wall, wall is at positive left-normal; normal to robot is opposite.
  const double left_nx = -ty, left_ny = tx;
  nx = -s * left_nx;
  ny = -s * left_ny;
  double tmin = std::numeric_limits<double>::max();
  double tmax = std::numeric_limits<double>::lowest();
  double sum_r2 = 0.0;
  int count = 0;
  for (const auto & p : points) {
    const double dx = p.first - mx, dy = p.second - my;
    const double along = dx * tx + dy * ty;
    tmin = std::min(tmin, along);
    tmax = std::max(tmax, along);
    const double r = dx * nx + dy * ny;
    sum_r2 += r * r;
    ++count;
  }
  out.tangent_x = tx;
  out.tangent_y = ty;
  out.normal_x = nx;
  out.normal_y = ny;
  out.offset = mx * nx + my * ny;
  out.gap = -out.offset;   // robot at origin
  out.support = std::max(0.0, tmax - tmin);
  out.residual = count > 0 ? std::sqrt(sum_r2 / count) : 1e9;
  const double support_score = std::clamp(out.support / std::max(0.05, cfg.min_support), 0.0, 1.0);
  const double residual_score = std::clamp(
    1.0 - out.residual / std::max(1e-3, cfg.max_residual), 0.0, 1.0);
  out.confidence = support_score * residual_score;
  out.valid = out.support >= cfg.min_support &&
              out.residual <= cfg.max_residual &&
    std::isfinite(out.gap) && out.gap > 0.0;
  return out.valid;
}

inline double wrapAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

/// Compute one edge-following candidate.  Side wall and gap errors mirror for
/// left/right; aligned wall with zero gap error produces zero angular command.
inline EdgeCleaningCommand computeEdgeCommand(
  const Pose2D & pose, int side, const std::vector<std::pair<double, double>> & points,
  double now, const EdgeCleaningConfig & cfg, EdgeCleaningState & state)
{
  EdgeCleaningCommand out;
  const int s = side >= 0 ? 1 : -1;
  EdgeLine line;
  if (fitEdgeLine(points, s, cfg, line) && line.confidence >= cfg.min_confidence) {
    state.line = line;
    state.confidence = line.confidence;
    state.gap = line.gap;
    state.tracking = line.confidence >= cfg.min_confidence;
    state.lost = false;
    state.last_valid_time = now;
    state.reason = "tracking";
  } else {
    state.confidence = 0.0;
    state.tracking = false;
    if (state.last_valid_time < -1e8 ||
        now - state.last_valid_time > cfg.lost_timeout) {
      state.lost = true;
      state.reason = "edge_lost";
      out.command = VelocityCommand(0.0, 0.0, 0.0);
      return out;
    }
    state.reason = "edge_hold_last";
  }
  if (state.lost || !state.tracking) {
    out.tracking = false;
    out.lost = state.lost;
    out.gap = state.gap;
    out.confidence = state.confidence;
    out.reason = state.reason;
    // Freeze on uncertainty/lost; never dive into a gap.
    out.command = VelocityCommand(0.0, 0.0, 0.0);
    return out;
  }
  const EdgeLine & ln = state.line;
  const double theta_t_body = std::atan2(ln.tangent_y, ln.tangent_x);
  double support = 0;
  for (const auto & pt : cfg.body)
    support = std::max(support, -ln.normal_x*pt.first - ln.normal_y*pt.second);
  const double tool = cfg.tool_radius - ln.normal_x*cfg.tool_x - ln.normal_y*cfg.tool_y;
  state.gap = ln.gap - tool;
  if (ln.gap < support + cfg.min_clearance) {
    state.tracking = false;
    state.reason = out.reason = "body_clearance";
    out.gap = state.gap;
    return out;
  }
  // The tracking target must remain outside the sweep guard even when
  // the brush is narrower than the chassis. Reserve room for small yaw errors.
  const double desired_clearance = cfg.min_clearance + (cfg.body.empty() ? 0.0 : .03);
  const double gap_err = ln.gap - std::max(tool + cfg.target_gap, support + desired_clearance);
  const double corr = std::clamp(std::atan(cfg.k_gap * gap_err),
                                 -cfg.max_heading_correction,
                                 cfg.max_heading_correction);
  // Tangent is fitted in the robot frame; convert the desired wall-following
  // heading into the global frame before comparing with the global pose yaw.
  const double desired = wrapAngle(pose.theta + theta_t_body +
                                   static_cast<double>(s) * corr);
  const double err = wrapAngle(desired - pose.theta);
  double v = cfg.max_linear * std::clamp(1.0 - std::fabs(err) / 1.2, 0.0, 1.0);
  double w = std::clamp(cfg.k_heading * err, -cfg.max_angular, cfg.max_angular);
  if (std::fabs(err) < 1e-4) w = 0.0;
  if (cfg.predictive) {
    // Enumerate short arcs, reject predicted body clearance violations,
    // track the working edge, then apply only the first command.
    double best = std::numeric_limits<double>::infinity();
    const double dt = std::clamp(cfg.lookahead_time, .2, 2.)/12;
    const double nominal = v;
    for (double fraction : {1., .65, .3}) {
      const double speed = nominal*fraction;
      for (int j=-12; j<=12; ++j) {
        const double omega = cfg.max_angular*j/12;
        double x=0, y=0, a=0, cost=0;
        for (int k=0; k<12; ++k) {
          x += dt*speed*std::cos(a+.5*dt*omega);
          y += dt*speed*std::sin(a+.5*dt*omega);
          a += dt*omega;
          const double nx = ln.normal_x*std::cos(a)+ln.normal_y*std::sin(a);
          const double ny = ln.normal_y*std::cos(a)-ln.normal_x*std::sin(a);
          const double axis = ln.gap + ln.normal_x*x + ln.normal_y*y;
          double body = 0;
          for (const auto & pt : cfg.body) body = std::max(body,-nx*pt.first-ny*pt.second);
          if (axis < body+cfg.min_clearance) {
            cost = std::numeric_limits<double>::infinity();
            break;
          }
          const double target = cfg.tool_radius-nx*cfg.tool_x-ny*cfg.tool_y+cfg.target_gap;
          const double e = axis-std::max(target,body+desired_clearance);
          const double h = a-theta_t_body;
          cost += 20*e*e + h*h + .03*omega*omega + .1*(1-fraction)*(1-fraction);
        }
        if (cost < best) { best=cost; v=speed; w=omega; }
      }
    }
    if (!std::isfinite(best)) {
      state.tracking = false;
      state.reason = out.reason = "no_feasible_arc";
      return out;
    }
  }
  out.command = VelocityCommand(v, 0.0, w);
  out.tracking = true;
  out.lost = false;
  out.gap = state.gap;
  out.confidence = ln.confidence;
  out.reason = "tracking";
  return out;
}

}  // namespace core
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION__NAV_CORE__EDGE_CLEANING_HPP_
