// TEB（官方 teb_local_planner 源码）在新节点里的控制器实现。
// 直接使用 vendored 的 teb_local_planner 0.8.4 的 TebOptimalPlanner 核心：
//   - 每一拍把「机器人当前位姿 + 前方路径」作为 initial plan 喂进去；
//   - 用新节点自己的局部 costmap 生成 ObstContainer（PointObstacle）；
//   - 调 planner.plan() + getVelocityCommand() 得到 (v, w)。
// 不是包一层预编译 .so，而是复用仓库里的官方源码。
#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <teb_local_planner/homotopy_class_planner.h>
#include <teb_local_planner/obstacles.h>
#include <teb_local_planner/optimal_planner.h>
#include <teb_local_planner/robot_footprint_model.h>
#include <teb_local_planner/teb_config.h>

#include "rosiwit_navigation/nav_core/i_controller.hpp"

namespace rosiwit_navigation
{
namespace controllers
{

class TebLocalController : public core::IControllerStrategy
{
public:
  bool initialize(const core::ControllerConfig & config) override;
  void setPath(const core::Path & path) override;
  core::VelocityCommand computeVelocityCommand(
      const core::Pose2D & current_pose,
      const core::VelocityCommand & current_velocity) override;
  bool isGoalReached(const core::Pose2D & current_pose) const override;
  size_t getCurrentWaypointIndex() const override { return idx_; }
  double getProgress() const override;
  void reset() override;
  void setVelocityLimit(double linear_x, double angular_z) override;
  std::string getName() const override { return "teb_local"; }
  std::string getVersion() const override { return "0.8.4"; }
  void setObstacles(const core::ObstacleArray & /*obstacles*/) override {}
  void setLocalCostmap(const core::CostmapGrid & grid) override { costmap_ = grid; }
  bool supportsFootprint() const override { return true; }
  bool supportsMultiDirection() const override { return false; }

private:
  void updateProgress(const core::Pose2D & pose);

  core::ControllerConfig cfg_;
  core::Path path_;
  core::CostmapGrid costmap_;
  teb_local_planner::TebConfig tcfg_;
  teb_local_planner::HomotopyClassPlanner planner_;
  teb_local_planner::ObstContainer obstacles_;
  teb_local_planner::RobotFootprintModelPtr robot_model_;
  size_t idx_ = 0;
  double max_vx_ = 0.8;
  double max_vw_ = 1.0;
  double goal_tol_ = 0.1;
  bool init_done_ = false;
};

}  // namespace controllers
}  // namespace rosiwit_navigation
