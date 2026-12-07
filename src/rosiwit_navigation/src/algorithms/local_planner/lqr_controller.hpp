#ifndef ROSIWIT_NAVIGATION__CONTROLLERS__LQR_CONTROLLER_HPP_
#define ROSIWIT_NAVIGATION__CONTROLLERS__LQR_CONTROLLER_HPP_

#include <string>
#include <vector>

#include "rosiwit_navigation/nav_core/i_controller.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"
#include "rosiwit_navigation/nav_core/logger.hpp"

namespace rosiwit_navigation
{
namespace controllers
{

/**
 * @class LqrController
 * @brief 路径跟踪用离散 LQR 控制器 (参考 ai-winter/ros_motion_planning 的
 *        lqr_controller, 去掉 Eigen 依赖, 3x3 Riccati 手写)
 *
 * 与 MPPI/DWA 的区别: 不是"采样+软代价", 而是对路径误差状态做最优反馈,
 * 横向误差理论上收敛到 0, 并用参考曲率前馈, 弯道不落后。
 */
class LqrController : public core::IControllerStrategy
{
public:
  LqrController();
  ~LqrController() override;

  bool initialize(const core::ControllerConfig& config) override;
  void setPath(const core::Path& path) override;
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
  std::string getDiagnostics() const override;
  void setObstacles(const core::ObstacleArray& obstacles) override { (void)obstacles; }
  void setLocalCostmap(const core::CostmapGrid& costmap) override;
  bool supportsFootprint() const override { return true; }

private:
  size_t findNearest(const core::Pose2D& pose) const;
  size_t lookaheadIndex(size_t from, double dist) const;
  double pathCurvature(size_t i) const;
  double pathTangent(size_t i) const;
  double normAngle(double a) const;
  /// 行进方向 (车头前方 0.35m) 的车体轮廓最大代价: >=100 撞, >60 贴边.
  int aheadCost(const core::Pose2D& pose, bool reverse) const;

  std::string name_;
  core::Logger logger_;
  core::ControllerConfig cfg_;
  core::Path path_;
  std::vector<double> path_s_;   // 累计弧长 (末端/段末减速用)
  size_t idx_ = 0;
  double max_vx_ = 0.30;
  double max_vw_ = 0.50;
  double max_ax_ = 0.30;
  double max_aw_ = 0.40;
  double goal_tol_ = 0.10;
  double lookahead_time_ = 1.2;
  double min_lookahead_ = 0.30;
  double max_lookahead_ = 0.90;
  double control_dt_ = 0.10;
  double q_x_ = 5.0, q_y_ = 5.0, q_theta_ = 1.0;
  double r_v_ = 1.0, r_w_ = 1.0;
  double tan_window_ = 0.15;      // 切线弧长窗口 (m)
  double curv_window_ = 0.40;     // 曲率弧长窗口 (m)
  double kappa_filter_ = 0.5;     // kappa 一阶低通 (1=关)
  double path_smooth_window_ = 0.0;  // 路径预平滑窗口 (m, 0=关)
  double lat_accel_ = 1.0;           // 曲率限速的横向加速度 (m/s^2)
  double feedforward_preview_ = 0.25;  // 前馈曲率预瞄 (m)
  double last_v_ = 0.0, last_w_ = 0.0;
  bool initialized_ = false;
  bool goal_reached_ = false;
  bool reverse_ = false;            // 当前段是否倒车跟随 (velocity_x < 0)
  core::CostmapGrid local_costmap_;
  bool has_local_costmap_ = false;
  core::Footprint footprint_;
  std::vector<std::pair<double, double>> footprint_samples_;
  // diagnostics
  double last_lateral_ = 0.0, last_heading_ = 0.0, last_kappa_ = 0.0;
};

}  // namespace controllers
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION__CONTROLLERS__LQR_CONTROLLER_HPP_
