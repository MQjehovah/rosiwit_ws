#ifndef ROSIWIT_NAVIGATION__CONTROLLERS__DWA_CONTROLLER_HPP_
#define ROSIWIT_NAVIGATION__CONTROLLERS__DWA_CONTROLLER_HPP_

#include <string>
#include <memory>
#include <vector>
#include <cmath>
#include "rosiwit_navigation/nav_core/i_controller.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"
#include "rosiwit_navigation/nav_core/logger.hpp"
#include "rosiwit_navigation/nav_core/footprint.hpp"

namespace rosiwit_navigation {
namespace controllers {

class DwaController : public core::IControllerStrategy {
public:
    DwaController();
    ~DwaController() override;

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
    void setObstacles(const core::ObstacleArray& obstacles) override;
    void setLocalCostmap(const core::CostmapGrid& costmap) override;
    bool supportsFootprint() const override { return true; }
    std::string getDiagnostics() const override;

private:
    struct Sample { double v, w; double heading, clearance, velocity; double cost; };
    struct VelocityBounds { double min_vx, max_vx, min_vw, max_vw; };

    std::string name_;
    core::Logger logger_;
    core::ControllerConfig cfg_;
    core::Path path_;
    core::ObstacleArray obstacles_;
    // 每拍预筛选: 只保留 DWA 一个仿真周期内可能碰到的障碍 (实车 128 个块的
    // 三重循环把 10Hz 控制环吃满, 控制器实际只有 2~4Hz).
    core::ObstacleArray near_obstacles_;
    core::CostmapGrid local_costmap_;
    bool has_local_costmap_ = false;
    core::Footprint footprint_;
    std::vector<std::pair<double, double>> footprint_samples_;
    size_t idx_;
    double max_vx_, min_vx_, max_vw_, max_accel_, max_dvw_;
    double goal_tol_, dt_, sim_time_;
    double lookahead_;   // carrot 弧长 (goal_front critic)
    bool initialized_, goal_reached_;
    int last_samples_{0};
    double last_best_v_{0.0}, last_best_w_{0.0}, last_best_cost_{0.0};
    double last_min_clearance_{0.0};
    double last_cross_track_{0.0};
    double last_carrot_x_{0.0}, last_carrot_y_{0.0};
    bool has_speed_profile_{false};
    int stuck_cycles_{0};
    size_t last_progress_idx_{0};
    core::Pose2D last_pose_;
    bool has_last_pose_{false};
    int nv_{10}, nw_{10};
    double w_carrot_{1.0}, w_heading_{0.6}, w_path_{0.8}, w_clearance_{0.5};
    double w_twirl_{0.15}, w_smooth_{0.15}, w_speed_{0.2}, w_osc_{0.8};
    double w_progress_{0.5}, w_stall_{0.5};

    std::vector<Sample> search(const core::Pose2D& pose, const core::VelocityCommand& vel);
    VelocityBounds dynamicWindow(const core::VelocityCommand& vel) const;
    core::Pose2D simulate(const core::Pose2D& pose, Sample& s) const;
    double headingCost(const core::Pose2D& pose) const;
    // 到前向路径的横向偏差: 只奖励"贴着线走"的候选, 避免在窄走廊里
    // 只看航向时一路切角贴墙 (实车 2026-11-03 22:20 偏出路径 0.45m).
    double pathCrossTrack(const core::Pose2D& pose) const;
    double clearanceCost(const core::Pose2D& pose) const;
    size_t findClosest(const core::Pose2D& pose) const;
    void filterObstacles(const core::Pose2D& pose);
    static double normAngle(double a);
};

}}  // namespaces
#endif
