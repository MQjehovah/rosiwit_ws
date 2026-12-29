#include "rosiwit_navigation/nav_core/docking_controller.hpp"

#include <algorithm>
#include <cmath>

#include "rosiwit_navigation/nav_core/charger_detector.hpp"

namespace rosiwit_navigation
{
namespace core
{
namespace
{

double normalizeAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

double clampAbs(double v, double limit)
{
  return std::max(-limit, std::min(limit, v));
}

}  // namespace

DockingController::DockingController(const DockingConfig & config)
{
  setConfig(config);
}

void DockingController::setConfig(const DockingConfig & config)
{
  config_ = config;
  if (!(config_.approach_distance > 0.05)) config_.approach_distance = 0.05;
  if (!(config_.approach_speed > 0.0)) config_.approach_speed = 0.15;
  if (!(config_.approach_min_speed > 0.0)) config_.approach_min_speed = 0.05;
  if (config_.approach_min_speed > config_.approach_speed) {
    config_.approach_min_speed = config_.approach_speed;
  }
  if (!(config_.forward_speed > 0.0)) config_.forward_speed = 0.05;
  if (!(config_.turn_speed > 0.0)) config_.turn_speed = 0.30;
  if (!(config_.approach_reach > 0.0)) config_.approach_reach = 0.08;
  if (!(config_.heading_tolerance > 0.0)) config_.heading_tolerance = 0.05;
  if (!(config_.jump_threshold > 0.0)) config_.jump_threshold = 0.20;
  if (!(config_.perception_timeout > 0.0)) config_.perception_timeout = 60.0;
  if (!(config_.push_lost_distance > 0.0)) config_.push_lost_distance = 1.0;
  if (!(config_.dock_set_dist > 0.0)) config_.dock_set_dist = 2.3;
  if (!(config_.check_reach_dist > 0.0)) config_.check_reach_dist = 0.3;
  if (!(config_.undock_max_yaw_diff > 0.0)) config_.undock_max_yaw_diff = 0.64;
}

void DockingController::reset()
{
  phase_ = DockPhase::IDLE;
  started_ = false;
  start_time_ = 0.0;
  has_pile_ = false;
  pile_ = ChargerPose();
  anchor_ = ChargerPose();
}

void DockingController::start(double now)
{
  reset();
  started_ = true;
  start_time_ = now;
  phase_ = DockPhase::WAIT_PERCEPTION;
}

DockingOutput DockingController::step(const Pose2D & robot,
                                      const ChargerPose & charger,
                                      bool dock_signal,
                                      double now)
{
  DockingOutput out;
  if (!started_) start(now);

  if (dock_signal) {
    phase_ = DockPhase::SUCCESS;
    out.phase = phase_;
    out.finished = true;
    out.success = true;
    out.result_code = 1;
    return out;
  }
  if (now - start_time_ > config_.perception_timeout) {
    phase_ = DockPhase::FAILED;
    out.phase = phase_;
    out.finished = true;
    out.success = false;
    out.result_code = -6;
    return out;
  }

  // Never let repeated control ticks (or a chain of small jumps) promote
  // another reflector. Only a new docking attempt can change the anchor.
  if (!charger.valid || !std::isfinite(charger.x + charger.y + charger.yaw) ||
      (has_pile_ &&
       (std::hypot(charger.x-anchor_.x, charger.y-anchor_.y) > config_.jump_threshold ||
        std::fabs(normalizeAngle(charger.yaw-anchor_.yaw)) > 0.35))) {
    phase_ = DockPhase::WAIT_PERCEPTION;
    out.phase = phase_;
    return out;
  }
  if (!has_pile_) {
    anchor_ = pile_ = charger;
    has_pile_ = true;
  } else if (charger.width >= .8 * pile_.width) {
    // A clipped plate still confirms presence, but its midpoint and normal
    // are biased. Update the approach geometry only from full observations.
    pile_.width = std::max(pile_.width,charger.width);
    pile_.x += .2 * (charger.x-pile_.x);
    pile_.y += .2 * (charger.y-pile_.y);
    pile_.yaw = normalizeAngle(pile_.yaw + .2 * normalizeAngle(charger.yaw-pile_.yaw));
    pile_.distance = charger.distance;
  }
  if (phase_ == DockPhase::WAIT_PERCEPTION) phase_ = DockPhase::APPROACH;
  const double dx = pile_.x-robot.x, dy = pile_.y-robot.y;
  const double c = std::cos(pile_.yaw), s = std::sin(pile_.yaw);
  const double along = c*dx+s*dy;
  const double lateral = c*dy-s*dx;
  const double remaining = along-config_.approach_distance;
  const double yaw_error = normalizeAngle(pile_.yaw-robot.theta);
  if (along <= 0 || (remaining <= 0 && std::fabs(lateral) > config_.approach_reach)) {
    phase_ = DockPhase::WAIT_PERCEPTION;
    out.phase = phase_;
    return out;
  }
  if ((phase_ == DockPhase::ALIGN || phase_ == DockPhase::PUSH) &&
      std::fabs(lateral) > config_.approach_reach) phase_ = DockPhase::APPROACH;
  if (phase_ == DockPhase::PUSH && std::fabs(yaw_error) > 2*config_.heading_tolerance)
    phase_ = DockPhase::ALIGN;

  // 状态切换允许同一拍串联 (APPROACH -> ALIGN -> PUSH).
  for (int guard = 0; guard < 4; ++guard) {
    if (phase_ == DockPhase::WAIT_PERCEPTION) {
      out.linear_x = 0.0;
      out.angular_z = 0.0;
      out.bypass_safety = false;
      break;
    }
    if (phase_ == DockPhase::APPROACH) {
      if (remaining <= config_.approach_reach &&
          std::fabs(lateral) <= config_.approach_reach) {
        phase_ = DockPhase::ALIGN;
        continue;
      }
      // Do not chase an almost coincident waypoint through a 90 degree
      // bearing change. Keep the panel in view near the handoff to ALIGN.
      const double correction = clampAbs(std::atan2(lateral, std::max(.16, remaining)), .48);
      const double heading_err = normalizeAngle(yaw_error + correction);
      if (std::fabs(heading_err) > config_.turn_align_angle) {
        out.linear_x = 0.0;
      } else {
        out.linear_x = std::max(config_.approach_min_speed,
                                std::min(config_.approach_speed, 0.5 * remaining));
      }
      out.angular_z = clampAbs(1.5 * heading_err, config_.turn_speed);
      out.bypass_safety = false;
      break;
    }
    if (phase_ == DockPhase::ALIGN) {
      const double err = yaw_error;
      if (std::fabs(err) <= config_.heading_tolerance) {
        phase_ = DockPhase::PUSH;
        continue;
      }
      out.linear_x = 0.0;
      out.angular_z = clampAbs(1.5 * err, config_.turn_speed);
      out.bypass_safety = false;
      break;
    }
    if (phase_ == DockPhase::PUSH) {
      out.linear_x = config_.forward_speed;
      out.angular_z = 0.0;
      out.bypass_safety = true;
      break;
    }
    out.linear_x = 0.0;
    out.angular_z = 0.0;
    out.bypass_safety = false;
    break;
  }
  out.phase = phase_;
  return out;
}

UndockPlan planUndocking(const DockingConfig & config,
                         const Pose2D & robot,
                         const Pose2D & target)
{
  UndockPlan plan;
  const double dx = target.x - robot.x;
  const double dy = target.y - robot.y;
  plan.distance = std::hypot(dx, dy);
  if (plan.distance > config.dock_set_dist) {
    plan.error = "target too far";
    return plan;
  }
  const double forward = dx * std::cos(robot.theta) + dy * std::sin(robot.theta);
  if (forward > 0.0) {
    plan.error = "target in front";
    return plan;
  }
  const double yaw_diff = normalizeAngle(target.theta - robot.theta);
  if (std::fabs(yaw_diff) > config.undock_max_yaw_diff) {
    plan.error = "target yaw mismatch";
    return plan;
  }
  plan.ok = true;
  plan.already_reached = plan.distance < config.check_reach_dist;
  return plan;
}

}  // namespace core
}  // namespace rosiwit_navigation
