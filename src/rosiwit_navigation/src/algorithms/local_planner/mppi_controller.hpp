#ifndef ROSIWIT_NAVIGATION__CONTROLLERS__MPPI_CONTROLLER_HPP_
#define ROSIWIT_NAVIGATION__CONTROLLERS__MPPI_CONTROLLER_HPP_

#include <cstddef>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "rosiwit_navigation/nav_core/i_controller.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"
#include "rosiwit_navigation/nav_core/logger.hpp"
#include "rosiwit_navigation/nav_core/footprint.hpp"

namespace rosiwit_navigation {
namespace controllers {

/// 轻量 MPPI 采样控制器 (核心库版本, 不依赖 Nav2).
///
/// 结构 (对齐 nav2_mppi_controller 的 Optimizer):
///   * 参考序列: 纵向 = 速度剖面上限包络 (加速度斜坡), 横向 = 曲率前馈;
///   * 标称控制序列 = 参考 + 上一拍学到的残差 (**热启动**, 左移一步);
///   * 每条采样 = 标称 + 噪声, 再按**加速度窗口** (a*dt) 逐步夹紧;
///     角速度噪声带时间相关 (全程偏置 + AR(1)), 才探索得出"持续转向绕开";
///   * 代价全部按 "每秒" 计再乘 dt, 各项量级可比;
///   * 权重 exp(-(c - c_min)/lambda), lambda 是温度, 必须和代价量级匹配;
///   * 障碍 = footprint 碰撞 (raw 栅格) + 间隙梯度 (到最近致命格的距离场);
///   * 左绕/右绕两族权重接近时只在较大一侧上平均 (选边 + 滞回).
///
/// 输入的 current_velocity 必须是**上一拍实际下发**的速度: 被安全层/限速压停
/// 后它是 0, 采样才会从静止出发. 拿"自己上一拍的输出"当状态会让推演和现实
/// 脱节 (车停着, 控制器却以为在以 0.8m/s 前进).
class MppiController : public core::IControllerStrategy {
public:
  MppiController();
  ~MppiController() override = default;

  bool initialize(const core::ControllerConfig& config) override;
  void setPath(const core::Path& path) override;
  void setTrajectory(const core::TimedTrajectory& traj) override;
  core::VelocityCommand computeVelocityCommand(
    const core::Pose2D& current_pose,
    const core::VelocityCommand& current_velocity) override;
  bool isGoalReached(const core::Pose2D& current_pose) const override;
  size_t getCurrentWaypointIndex() const override;
  double getProgress() const override;
  void reset() override;
  void setVelocityLimit(double linear_x, double angular_z) override;
  std::string getName() const override;
  std::string getVersion() const override;
  void setObstacles(const core::ObstacleArray& obstacles) override;
  void setLocalCostmap(const core::CostmapGrid& costmap) override;
  bool supportsFootprint() const override { return true; }
  /// 见 IControllerStrategy::usesCommandedVelocity().
  bool usesCommandedVelocity() const override { return true; }
  bool hardStopRequested() const override { return hard_stop_requested_; }
  std::string getDiagnostics() const override;
  /// 上一拍重要性权重的有效样本数 (Σw)²/Σw². 塌到个位数说明温度 lambda
  /// 相对代价量级过小, 加权平均已经退化成"取最小代价样本".
  double lastEffectiveSampleSize() const { return last_ess_; }

private:
  friend class MppiSampler;
  uint64_t path_version_ = 0;
  struct Control { double v{0.0}; double w{0.0}; };

  size_t nearestPathIndex(const core::Pose2D& pose) const;
  size_t nearestPathIndex(const core::Pose2D& pose, size_t begin, size_t end) const;
  /// Path index window [+begin, +max_dist] (distance based; nav2 lookahead semantics).
  size_t pathWindowEnd(size_t begin, double max_dist) const;
  static double normAngle(double a);
  static core::Pose2D integrate(
    const core::Pose2D& pose, double v, double w, double dt);
  /// Rebuild ref_v_profile_/ref_w_profile_ (path-indexed reference from traj_
  /// by arc length).  Called when the path or trajectory changes.
  void rebuildSpeedProfile();
  void rebuildArcLength();
  double arcBetween(size_t a, size_t b) const;
  double curvatureAt(size_t i) const;
  /// 路径前段 [0, max_arc] 弧长内离 pose 最近的点 (见 setPath 注释).
  static size_t nearestIndexNear(const core::Path& path,
                                 const core::Pose2D& pose, double max_arc);
  double refSpeedAt(size_t i) const;
  double refYawRateAt(size_t i) const;
  double refYawAt(size_t i) const;
  double lateralErrorAt(const core::Pose2D& p, size_t i) const;
  /// footprint 离最近障碍的间隙 (m); *collide = 有采样点压在致命格上.
  double clearanceAt(const core::Pose2D& p, bool* collide, bool executing = false) const;
  /// 参考序列: ref_v_[t] = 速度剖面上限包络, ref_w_[t] = 曲率前馈,
  /// ref_clear_[t] = 参考轨迹自己的间隙; 返回斜坡在时域内走过的弧长.
  double buildReference(const core::Pose2D & pose, double base_v);

  std::string name_;
  core::Logger logger_;
  core::ControllerConfig cfg_;
  core::Path path_;
  std::vector<double> s_;             // path_ 每个点的累计弧长
  core::TimedTrajectory traj_;   // 可选: 时间参数化轨迹 (speed critic 目标)
  /// 按 path_ 点索引的参考速度/角速度 (由 traj_ 按弧长重采样).
  std::vector<double> ref_v_profile_;
  std::vector<double> ref_w_profile_;
  /// 上一控制周期的位姿: 用于把最近点前进量限制在"本周期实际移动距离"内,
  /// 防止 U 型回折处 idx 每拍向窗口最远处冲浪、跳到相邻车道.
  core::Pose2D last_progress_pose_;
  bool has_progress_pose_{false};
  /// 最近一次 computeVelocityCommand 的位姿: setPath() 用它在换路径后重定位进度.
  core::Pose2D last_pose_;
  bool has_last_pose_{false};
  core::CostmapGrid local_costmap_;
  /// 局部图上每格到最近致命格的距离 (m). 空 = 无图.
  std::vector<float> clearance_;
  core::ObstacleArray obstacles_;     // 仅在没有局部图时用作兜底
  core::Footprint footprint_;
  std::vector<std::pair<double, double>> footprint_samples_;
  double circ_radius_{0.0};
  bool has_local_costmap_{false};
  bool initialized_{false};
  bool reverse_mode_{false};
  bool allow_reverse_{true};
  bool warm_{false};                  // nominal_/resid_w_ 是上一拍的解 (可左移热启动)
  int align_dir_{0};                  // 路径原地旋转段: 锁存转向方向, 避免过冲后来回翻
  int commit_side_{0};                // 选边: +1 右绕 / -1 左绕 / 0 未选
  bool ref_blocked_{false};           // 参考轨迹 (贴剖面不转向) 被障碍挡住
  size_t idx_{0};

  double max_vx_{0.5};
  double max_vw_{1.0};
  double max_ax_{0.4};
  double max_aw_{0.8};
  double goal_tol_{0.2};

  int horizon_{20};
  int samples_{160};
  double dt_{0.1};
  double lambda_{0.8};
  double sigma_v_{0.18};
  double sigma_w_{0.35};
  double path_weight_{2.0};
  double heading_weight_{0.4};
  double obstacle_weight_{0.03};
  double smooth_weight_ = 0.0;
  double control_weight_{0.03};
  double speed_weight_{2.0};
  double angular_weight_{2.0};
  double goal_weight_{1.5};
  double clearance_ref_{0.5};
  double twirl_weight_{0.1};
  int time_budget_ms_{40};            // 单拍采样时间预算 (慢平台少采, 不拖垮控制拍)

  std::vector<Control> nominal_;      // 当前标称控制序列 (H)
  std::vector<double> resid_w_;       // 角速度残差 = 标称角速度 - 曲率前馈 (H)
  std::vector<double> ref_v_;         // 本拍参考: 速度剖面上限包络 (H)
  std::vector<double> ref_w_;         // 本拍参考: 角速度前馈 (H)
  std::vector<double> ref_clear_;     // 本拍参考轨迹自己的间隙 (H)
  std::vector<double> sample_v_;      // K*H
  std::vector<double> sample_w_;      // K*H
  std::vector<double> sample_cost_;   // K: 先放代价, 后放权重
  std::vector<double> sample_turn_;   // K: 相对前馈的净转向量 (rad), 选边用
  std::vector<int> sample_len_;
  std::vector<uint8_t> sample_valid_;       // K: 每条样本的有效步数 (碰撞后截断)
  std::mt19937 rng_{5489u};
  double last_min_cost_{0.0};
  double last_mean_cost_{0.0};
  double last_best_v_{0.0};
  double last_best_w_{0.0};
  double last_output_v_{0.0};
  double last_output_w_{0.0};
  double last_goal_error_{0.0};
  size_t last_nearest_idx_{0};
  double last_ess_{0.0};              // 有效样本数
  int last_samples_used_{0};
  double last_clearance_{0.0};
  bool last_in_collision_{false};
  bool hard_stop_requested_{false};
  bool last_validation_failed_{false};
  int last_valid_samples_{0};
  std::string last_fallback_reason_;
};

}  // namespace controllers
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION__CONTROLLERS__MPPI_CONTROLLER_HPP_
