// ============================================================
// 动态障碍轨迹预测 (ROS 无关, 纯 C++17)
//
// 输入: 一帧带 id/位置/速度的跟踪障碍 (map 系) + 机器人位姿
// 输出: 每条障碍在未来 N 个时刻 (默认 0.0/0.5/1.0/1.5 s) 的预测位置,
//       以及按时刻取圆的 core::ObstacleArray 便捷视图。
//
// 模型: 恒速 + 简单转弯 (圆弧, 用 omega)。没有速度 (< min_speed) 时
//       退化成静止, 未来所有时刻都等于当前位置。
//
// 设计约束: 不 include 任何 ros/ 头, 核心库可独立单测。
// 上层 (ROS 节点 / TEB) 只负责把 /tracked_obstacles 转成 ObstacleMotion
// 并在每个控制周期调用一次 predict()。
// ============================================================
#ifndef ROSIWIT_NAVIGATION__NAV_CORE__OBSTACLE_PREDICTOR_HPP_
#define ROSIWIT_NAVIGATION__NAV_CORE__OBSTACLE_PREDICTOR_HPP_

#include <cstddef>
#include <vector>

#include "rosiwit_navigation/nav_core/obstacle_tracker.hpp"  // TrackedObstacle
#include "rosiwit_navigation/nav_core/types.hpp"             // Pose2D / Obstacle / ObstacleArray

namespace rosiwit_navigation
{
namespace core
{

/// 一帧跟踪障碍的运动状态 (map 系)。
/// 与 core::TrackedObstacle 的区别: 额外带朝向 yaw 和角速度 omega,
/// 二者都是可选的 (has_yaw/has_omega), 缺失时用速度方向/恒速退化。
struct ObstacleMotion
{
  int id = -1;
  double x = 0.0;
  double y = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double yaw = 0.0;      ///< 障碍朝向 (rad), 仅在 has_yaw 时有效
  double omega = 0.0;    ///< 障碍角速度 (rad/s), 仅在 has_omega 时有效
  double radius = 0.2;   ///< 障碍外接圆半径 (m)
  bool has_yaw = false;
  bool has_omega = false;
};

/// 某一条障碍在某个预测时刻的状态。
struct PredictedPoint
{
  double t = 0.0;   ///< 相对当前帧的预测时刻 (s), 0 = 当前状态
  double x = 0.0;   ///< map 系
  double y = 0.0;
  double vx = 0.0;  ///< 该时刻速度 (m/s), 静止时为 0
  double vy = 0.0;
  double yaw = 0.0; ///< 该时刻朝向 (rad)
};

/// 一条障碍的预测轨迹。
struct PredictedTrack
{
  int id = -1;
  double radius = 0.2;
  double speed = 0.0;          ///< 当前速度模长 (m/s)
  double closing_speed = 0.0;  ///< 相对机器人接近速度 (>0 = 正在靠近)
  double min_dist = 0.0;       ///< 预测窗口内与机器人中心的最小距离 (m)
  bool moving = false;         ///< false = 退化为静止
  std::vector<PredictedPoint> points;  ///< 按 t 升序

  /// 取最接近 t 的预测点; 空轨迹返回 nullptr。
  const PredictedPoint * at(double t) const;
  /// 最后一个预测点 (最远时刻); 空轨迹返回 nullptr。
  const PredictedPoint * back() const;
};

/// 一帧预测结果。
struct PredictionFrame
{
  double stamp = 0.0;      ///< 输入帧时间戳 (由调用方给, 本类不解释)
  double horizon = 0.0;    ///< 实际预测时长 (s)
  bool has_robot_pose = false;
  Pose2D robot_pose;
  std::vector<PredictedTrack> tracks;

  bool empty() const { return tracks.empty(); }
  size_t size() const { return tracks.size(); }

  /// 按 id 查找; 找不到返回 nullptr。
  const PredictedTrack * find(int id) const;

  /// 指定时刻的障碍圆 (每个 id 取最近采样点), 供 core::ObstacleArray
  /// 消费者 (DWA/MPPI/SafetyMonitor 等) 直接使用。
  ObstacleArray obstaclesAt(double t) const;
};

struct ObstaclePredictorConfig
{
  /// 预测总时长 (s)。sample_times 里超过它的时刻会被裁掉。
  double horizon = 1.5;
  /// 采样时刻 (s)。为空时按 `dt` 从 0 生成到 horizon。
  std::vector<double> sample_times{0.0, 0.5, 1.0, 1.5};
  /// 生成采样时刻用的步长 (仅 sample_times 为空时使用)。
  double dt = 0.5;
  /// 速度低于它视为静止 (跟踪抖动死区)。
  double min_speed = 0.05;
  /// 速度上限: 超过它的速度按上限截断 (跟踪器离群值保护)。
  double max_speed = 2.0;
  /// 只预测离机器人 max_range 以内的障碍; <= 0 关闭过滤。
  double max_range = 10.0;
  /// |omega| 上限, 超过视为不可信 -> 回退到恒速。
  double max_omega = 3.0;
  /// 是否使用 omega 走圆弧模型。
  bool use_turning = true;
  /// 最多输出多少条障碍 (按离机器人距离取近的)。
  size_t max_tracks = 32;
};

class ObstaclePredictor
{
public:
  explicit ObstaclePredictor(const ObstaclePredictorConfig & config = ObstaclePredictorConfig());

  void setConfig(const ObstaclePredictorConfig & config) { config_ = config; }
  const ObstaclePredictorConfig & config() const { return config_; }

  /// 预测一帧障碍。robot_pose 用于距离过滤 / 接近速度 / 最小距离统计。
  PredictionFrame predict(
    const std::vector<ObstacleMotion> & obstacles,
    const Pose2D & robot_pose,
    double stamp = 0.0) const;

  /// 不关心机器人位姿时的重载 (跳过距离过滤与接近速度)。
  PredictionFrame predict(
    const std::vector<ObstacleMotion> & obstacles,
    double stamp = 0.0) const;

  /// 当前生效的采样时刻 (已排序 + 裁剪到 horizon)。
  std::vector<double> sampleTimes() const;

  /// 便捷转换: core::TrackedObstacle -> ObstacleMotion (无 yaw/omega,
  /// 即恒速模型)。ROS 侧拿到 /tracked_obstacles 后一行即可转换。
  static std::vector<ObstacleMotion> fromTracked(const std::vector<TrackedObstacle> & tracks);

private:
  /// robot_pose 为空时跳过距离过滤 / 接近速度 / 最小距离统计。
  PredictionFrame predictImpl(
    const std::vector<ObstacleMotion> & obstacles,
    const Pose2D * robot_pose,
    double stamp) const;

  ObstaclePredictorConfig config_;
};

}  // namespace core
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION__NAV_CORE__OBSTACLE_PREDICTOR_HPP_
