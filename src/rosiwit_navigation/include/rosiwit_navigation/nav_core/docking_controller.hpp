// ============================================================
// 对桩 / 退桩状态机 (旧 robot_movebase navi_cmd=10/11 的简化移植)
//
// 对桩: 等感知 -> 开到桩前 approach_distance 中点 -> 原地对正桩法向 ->
//       低速直线前怼 (bypass_safety, 桩本身就是目标), 底盘 dock 信号置位成功.
// 退桩: 校验目标点在车后/朝向差/距离上限后, 由导航直接直线后退到目标附近.
// ROS 无关, 可单测.
// ============================================================
#ifndef ROSIWIT_NAVIGATION__NAV_CORE_DOCKING_CONTROLLER_HPP_
#define ROSIWIT_NAVIGATION__NAV_CORE_DOCKING_CONTROLLER_HPP_

#include <string>

#include "rosiwit_navigation/nav_core/charger_detector.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation
{
namespace core
{

struct DockingConfig
{
  double approach_distance = 1.0;    // 桩前中继点距离 (m)
  double approach_speed = 0.15;      // 驶向中继点最大线速度
  double approach_min_speed = 0.05;
  double forward_speed = 0.05;       // 对桩最后直线前怼速度
  double turn_speed = 0.30;          // 原地转向最大角速度
  double turn_align_angle = 0.40;    // 航向误差大于该值先原地转
  double approach_reach = 0.08;      // 到达中继点判定 (m)
  double heading_tolerance = 0.05;   // 对正桩法向判定 (rad)
  double jump_threshold = 0.20;      // 桩位姿跳变阈值 (m), 超过重新等感知
  double perception_timeout = 60.0;  // 对桩总超时 (s), 旧 600 个控制周期
  double push_lost_distance = 1.0;   // 感知丢失但距桩小于该值 -> 直接前怼
  double dock_set_dist = 2.3;        // 退桩目标点最远距离 (m)
  double check_reach_dist = 0.3;     // 退桩目标点到达判定 (m)
  double undock_max_yaw_diff = 0.64; // 退桩目标朝向与车头最大差 (rad)
};

enum class DockPhase
{
  IDLE = 0,
  WAIT_PERCEPTION,
  APPROACH,
  ALIGN,
  PUSH,
  SUCCESS,
  FAILED,
};

struct DockingOutput
{
  DockPhase phase = DockPhase::WAIT_PERCEPTION;
  double linear_x = 0.0;
  double angular_z = 0.0;
  bool bypass_safety = false;  // 仅 PUSH 阶段: 桩本身在安全停车区内
  bool finished = false;
  bool success = false;
  int result_code = 0;         // 1 成功; -6 感知/总超时
};

struct UndockPlan
{
  bool ok = false;
  bool already_reached = false;
  double distance = 0.0;
  std::string error;
};

class DockingController
{
public:
  explicit DockingController(const DockingConfig & config = DockingConfig());

  void setConfig(const DockingConfig & config);
  const DockingConfig & config() const { return config_; }

  void reset();
  void start(double now);
  bool active() const { return phase_ != DockPhase::IDLE; }

  DockingOutput step(const Pose2D & robot,
                     const ChargerPose & charger,
                     bool dock_signal,
                     double now);

  DockPhase phase() const { return phase_; }

private:
  DockingConfig config_;
  DockPhase phase_ = DockPhase::IDLE;
  bool started_ = false;
  double start_time_ = 0.0;
  bool has_pile_ = false;
  ChargerPose pile_;
  // Outlier charger jumps are ignored until 3 consistent frames confirm them.
  ChargerPose jump_candidate_;
  bool has_jump_candidate_ = false;
  int jump_candidate_frames_ = 0;
};

/// 旧退桩前置校验: 目标点在车后、距离 <= dock_set_dist、朝向差 <= max_yaw_diff.
UndockPlan planUndocking(const DockingConfig & config,
                         const Pose2D & robot,
                         const Pose2D & target);

}  // namespace core
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION__NAV_CORE_DOCKING_CONTROLLER_HPP_
