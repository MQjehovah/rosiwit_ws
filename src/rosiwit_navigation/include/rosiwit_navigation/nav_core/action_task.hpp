// ============================================================================
// action_task.hpp — 单目标任务状态机 (ROS 无关)
//
// 定位: 这是"算法层的任务执行语义", 不是接口层。
//   * 接口层 (ROS1/ROS2 薄层) 只负责: 报文解析、话题/action 收发、TF/地图订阅。
//   * 本状态机负责: 单点/路径跟随/原地旋转/倒车的运行状态、进度、到位判定、
//     卡死看门狗, 以及"位置到位后再对齐目标航向"这条旧导航的行为。
// 两种接口层 (robot_movebase action / 原生 goal) 共用同一份实现。
// ============================================================================
#ifndef ROSIWIT_NAVIGATION__NAV_CORE__ACTION_TASK_HPP_
#define ROSIWIT_NAVIGATION__NAV_CORE__ACTION_TASK_HPP_

#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation
{
namespace core
{

enum class ActionKind
{
  IDLE = 0,
  NAVIGATE,     // 规划到目标点 (可带末端航向对齐)
  FOLLOW_PATH,  // 直接跟踪一条已有路径
  ROTATE,       // 原地旋转 (默认 180°)
  BACK_OFF,     // 直线倒车
};

enum class ActionTaskStatus
{
  IDLE = 0,
  RUNNING,
  SUCCEEDED,
  FAILED_STUCK,
};

struct ActionTaskConfig
{
  double goal_yaw_tolerance = 0.10;   // 位置到位后允许的航向误差 (rad)
  double rotate_tolerance = 0.05;     // 原地旋转完成阈值 (rad)
  double stuck_timeout = 60.0;        // 无进展超时 (s), <=0 关闭
  double progress_distance = 0.25;    // 判定"有进展"的位移 (m)
  double progress_yaw = 0.15;         // 判定"有进展"的转角 (rad)
  double back_speed = 0.10;           // 倒车线速度 (m/s)
  double rotate_speed = 0.60;         // 旋转角速度上限 (rad/s)
};

struct ActionTaskCommand
{
  ActionKind kind = ActionKind::IDLE;
  bool final_rotate = false;     // 位置到位后是否对齐 final_yaw
  double final_yaw = 0.0;
  double rotate_angle = 3.14159265358979323846;  // ROTATE: 相对当前航向的角度
  double back_distance = 0.0;    // BACK_OFF: 倒车距离 (m)
};

// Rotate -> straight -> rotate-back terminal correction geometry.  When the
// start and end headings are equal, the lever-arm translation of an offset
// axle cancels between the two pivots and the net base displacement equals
// the straight leg along the travel heading.
struct TerminalAdjustMotion
{
  bool valid = false;
  bool reverse = false;
  double robot_heading = 0.0;
  double motion_heading = 0.0;
  double distance = 0.0;
  double turn_angle = 0.0;
};

TerminalAdjustMotion planTerminalAdjustMotion(const Pose2D & current,
                                               const Pose2D & goal);

// A snapped endpoint comes from an unreachable requested goal.  Accept the
// reached substitute when its distance from the requested goal stays within
// the larger of normal goal tolerance and the planner's snap tolerance.
bool snappedGoalErrorAcceptable(bool goal_snapped, double xy_error,
                                double goal_tolerance,
                                double planner_goal_tolerance);

// Terminal correction must use the same (or stricter) yaw acceptance as the
// action task, otherwise it can declare completion while the task still sees
// an out-of-tolerance final heading and immediately fails on the stale timer.
double terminalYawTolerance(double goal_tolerance_yaw,
                            double task_goal_yaw_tolerance);

// Rotate back to the requested goal heading after a terminal correction move,
// falling back to the start heading only when no valid goal yaw is available.
double terminalAdjustTargetYaw(bool goal_valid, double goal_yaw,
                               double fallback_yaw);

class ActionTask
{
public:
  ActionTask() = default;

  void configure(const ActionTaskConfig & config) { config_ = config; }
  const ActionTaskConfig & config() const { return config_; }

  // 开始任务. 返回 false 表示命令为空 (IDLE), 调用方应直接结束.
  bool start(const ActionTaskCommand & command, const Pose2D & pose, double now);

  // 每个控制周期调用一次.
  //   xy_reached     : 控制器是否已到达路径终点 (NAVIGATE/FOLLOW_PATH)
  //   path_progress  : 控制器给出的 0..1 进度 (NAVIGATE/FOLLOW_PATH)
  ActionTaskStatus update(const Pose2D & pose, double now,
                          bool xy_reached, double path_progress,
                          bool stopped = true);

  void reset();

  /// 恢复动作 (倒车/原地转/清代价地图等待) 期间上层不走 update(), 但车确实在动:
  /// 用一个显式入口把"刚动过"告诉状态机, 否则卡死看门狗会把恢复期间的时间也算成
  /// "无进展", 恢复一结束就立刻 FAILED_STUCK。
  /// 同时解除已锁存的 FAILED_STUCK: 恢复成功 = 还有戏, 必须重新进入 RUNNING,
  /// 否则 update() 会永远返回 FAILED_STUCK (它是终态), 形成"恢复 -> 判卡死 -> 恢复"死循环。
  void noteMotion(const Pose2D & pose, double now);

  ActionKind kind() const { return command_.kind; }
  ActionTaskStatus status() const { return status_; }
  bool active() const { return status_ == ActionTaskStatus::RUNNING; }
  double progress() const;

  // 原地旋转 (ROTATE, 或 NAVIGATE 的末端航向对齐)
  bool rotating() const { return rotating_; }
  double rotationTarget() const { return rotation_target_; }
  double rotationCommand(const Pose2D & pose) const;

  // 倒车
  bool backing() const { return backing_; }
  double backRemaining() const;
  double backOffCommand() const;

private:
  double angleError(double target, double current) const;
  void anchorProgress(const Pose2D & pose, double now);
  bool rotationDone(const Pose2D & pose) const;

  ActionTaskConfig config_;
  ActionTaskCommand command_;
  ActionTaskStatus status_ = ActionTaskStatus::IDLE;

  bool rotating_ = false;
  double rotation_target_ = 0.0;

  bool backing_ = false;
  double back_target_ = 0.0;
  double back_traveled_ = 0.0;
  Pose2D back_last_pose_;

  Pose2D progress_pose_;
  double progress_yaw_ = 0.0;
  double progress_time_ = 0.0;
  double progress_ = 0.0;
};

}  // namespace core
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION__NAV_CORE__ACTION_TASK_HPP_
