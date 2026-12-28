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
  jump_candidate_ = ChargerPose();
  has_jump_candidate_ = false;
  jump_candidate_frames_ = 0;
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

  if (charger.valid) {
    const double jump = has_pile_
      ? std::hypot(charger.x - pile_.x, charger.y - pile_.y) : 0.0;
    if (has_pile_ && jump > config_.jump_threshold) {
      // 桩面反光板分块会造成单帧跳变. 不再立即清空桩位/切 WAIT_PERCEPTION:
      // 忽略离群帧, 连续 3 帧一致后才真正接受新桩位.
      if (has_jump_candidate_ &&
          std::hypot(charger.x - jump_candidate_.x,
                     charger.y - jump_candidate_.y) <=
            std::max(0.05, config_.jump_threshold * 0.5)) {
        ++jump_candidate_frames_;
      } else {
        jump_candidate_ = charger;
        has_jump_candidate_ = true;
        jump_candidate_frames_ = 1;
      }
      if (jump_candidate_frames_ >= 3) {
        pile_ = charger;
        has_pile_ = true;
        jump_candidate_ = ChargerPose();
        has_jump_candidate_ = false;
        jump_candidate_frames_ = 0;
        if (phase_ == DockPhase::WAIT_PERCEPTION ||
            phase_ == DockPhase::PUSH) {
          phase_ = DockPhase::APPROACH;
        }
      }
      // else: keep previous pile/phase for this outlier frame.
    } else {
      pile_ = charger;
      has_pile_ = true;
      jump_candidate_ = ChargerPose();
      has_jump_candidate_ = false;
      jump_candidate_frames_ = 0;
      if (phase_ == DockPhase::WAIT_PERCEPTION) phase_ = DockPhase::APPROACH;
    }
  } else {
    // Driving/pushing phases require a live pile observation. Do not keep
    // pushing blind when detection is lost.
    if (phase_ == DockPhase::APPROACH || phase_ == DockPhase::ALIGN ||
        phase_ == DockPhase::PUSH) {
      phase_ = DockPhase::WAIT_PERCEPTION;
    }
    jump_candidate_ = ChargerPose();
    has_jump_candidate_ = false;
    jump_candidate_frames_ = 0;
  }

  // 状态切换允许同一拍串联 (APPROACH -> ALIGN -> PUSH).
  for (int guard = 0; guard < 4; ++guard) {
    if (phase_ == DockPhase::WAIT_PERCEPTION) {
      out.linear_x = 0.0;
      out.angular_z = 0.0;
      out.bypass_safety = false;
      break;
    }
    if (phase_ == DockPhase::APPROACH) {
      if (!has_pile_) {
        phase_ = DockPhase::WAIT_PERCEPTION;
        continue;
      }
      const double dx = std::cos(pile_.yaw);
      const double dy = std::sin(pile_.yaw);
      const double mid_x = pile_.x - config_.approach_distance * dx;
      const double mid_y = pile_.y - config_.approach_distance * dy;
      const double dist_mid = std::hypot(mid_x - robot.x, mid_y - robot.y);
      const double dist_pile = std::hypot(pile_.x - robot.x, pile_.y - robot.y);
      if (dist_mid <= config_.approach_reach ||
          dist_pile <= config_.approach_distance) {
        phase_ = DockPhase::ALIGN;
        continue;
      }
      const double heading_err = normalizeAngle(
        std::atan2(mid_y - robot.y, mid_x - robot.x) - robot.theta);
      if (std::fabs(heading_err) > config_.turn_align_angle) {
        out.linear_x = 0.0;
      } else {
        out.linear_x = std::max(config_.approach_min_speed,
                                std::min(config_.approach_speed, 0.5 * dist_mid));
      }
      out.angular_z = clampAbs(1.5 * heading_err, config_.turn_speed);
      out.bypass_safety = false;
      break;
    }
    if (phase_ == DockPhase::ALIGN) {
      if (!has_pile_) {
        phase_ = DockPhase::WAIT_PERCEPTION;
        continue;
      }
      const double err = normalizeAngle(pile_.yaw - robot.theta);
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
