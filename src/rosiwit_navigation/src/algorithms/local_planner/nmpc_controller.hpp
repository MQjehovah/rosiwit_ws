// NMPC (nonlinear MPC) differential-drive path tracker.
//
// State   x = [px, py, theta, v, w]   (5)
// Control u = [a, alpha]              (2)
// Model   (Euler, dt = ControllerConfig::control_dt):
//   px += v*cos(theta)*dt   py += v*sin(theta)*dt   theta += w*dt
//   v  += a*dt              w  += alpha*dt
//
// Solver: iLQR (Gauss-Newton) with analytic dynamics Jacobians (A: 5x5,
// B: 5x2) and analytic cost gradient/Hessian.  No third-party solver.
#ifndef ROSIWIT_NAVIGATION__CONTROLLERS__NMPC_CONTROLLER_HPP_
#define ROSIWIT_NAVIGATION__CONTROLLERS__NMPC_CONTROLLER_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "rosiwit_navigation/nav_core/i_controller.hpp"
#include "rosiwit_navigation/nav_core/trajectory.hpp"
#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation
{
namespace controllers
{

/// Tunables that are not part of core::ControllerConfig (so types.hpp stays
/// untouched).  Defaults are the ones used by the closed-loop tests.
struct NmpcParams
{
  int horizon = 25;
  int iterations = 3;
  double weight_path = 10.0;
  double weight_heading = 6.0;
  double weight_velocity = 4.0;
  double weight_accel = 0.5;
  double weight_jerk = 0.5;
  double weight_alpha = 0.3;
  double weight_obstacle = 50.0;
  double obstacle_dist = 0.35;
  double goal_tolerance = 0.10;
};

/// Internally used reference sample (exposed only so the free cost helpers in
/// nmpc_controller.cpp can share it; not part of the public controller API).
struct NmpcReference
{
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double v = 0.0;        // signed reference speed
  double v_limit = 1e9;  // curvature / braking speed cap (>= 0)
};

class NmpcController : public core::IControllerStrategy
{
public:
  NmpcController() = default;
  ~NmpcController() override = default;

  bool initialize(const core::ControllerConfig & config) override;
  void setPath(const core::Path & path) override;
  void setTrajectory(const core::TimedTrajectory & trajectory) override;
  core::VelocityCommand computeVelocityCommand(
      const core::Pose2D & current_pose,
      const core::VelocityCommand & current_velocity) override;
  bool isGoalReached(const core::Pose2D & current_pose) const override;
  size_t getCurrentWaypointIndex() const override;
  double getProgress() const override;
  void reset() override;
  void setVelocityLimit(double linear_x, double angular_z) override;
  std::string getName() const override;
  std::string getVersion() const override;
  void setObstacles(const core::ObstacleArray & obstacles) override;
  void setLocalCostmap(const core::CostmapGrid & costmap) override;
  bool supportsFootprint() const override { return true; }
  bool supportsMultiDirection() const override { return false; }
  bool supportsInPlaceRotation() const override { return false; }
  std::string getDiagnostics() const override;

  /// External tuning hook (core::ControllerConfig has no NMPC fields).
  void setParams(const NmpcParams & params);

private:
  struct Control
  {
    double a = 0.0;
    double alpha = 0.0;
  };

  /// Re-sample path, build arc length / curvature / reference speed tables.
  void rebuild();
  /// Curvature speed caps + backward braking reachability (uses max_vw_).
  void rebuildSpeedLimits();
  /// Reference speed profile: path.velocity_x (or cruise) overlaid with traj_.
  void rebuildRefVelocity();

  size_t nearestPathIndex(const core::Pose2D & pose, size_t begin, size_t end) const;
  size_t pathWindowEnd(size_t begin, double max_dist) const;
  void updateProgress(const core::Pose2D & pose);

  void refAt(double s, NmpcReference * out) const;
  double pathSpeedAt(size_t index) const;
  double speedCapAt(size_t index) const;

  /// Hard safety gates (last resort, independent of the optimizer).
  bool obstacleAhead(const core::Pose2D & pose) const;
  bool footprintCollides(double x, double y, double theta) const;
  bool costmapAhead(const core::Pose2D & pose) const;
  bool costmapArcBlocked(const core::Pose2D & pose, double v, double w) const;

  /// Runs iLQR.  Returns false on NaN / divergence; outputs stay untouched.
  bool solve(
      double px, double py, double theta, double v0, double w0,
      double * a0, double * alpha0);

  std::string name_{"nmpc"};
  NmpcParams params_;
  core::ControllerConfig cfg_;
  core::Path path_;
  core::TimedTrajectory traj_;

  std::vector<double> s_;          // cumulative arc length per path point
  std::vector<double> kappa_;      // Menger curvature per point
  std::vector<double> v_curve_;    // curvature/braking speed cap per point
  std::vector<double> ref_v_;      // signed reference speed per point
  bool has_velocity_profile_{false};
  double s_total_{0.0};

  core::CostmapGrid local_costmap_;
  core::ObstacleArray obstacles_;
  core::Footprint footprint_;
  std::vector<std::pair<double, double>> footprint_samples_;
  bool has_local_costmap_{false};

  core::Pose2D last_progress_pose_;
  bool has_last_progress_{false};

  std::vector<Control> u_seq_;  // warm start control sequence
  bool warm_start_{false};

  bool initialized_{false};
  size_t idx_{0};
  double s_cur_{0.0};

  double max_vx_{0.5};
  double max_vw_{1.0};
  double max_ax_{0.5};
  double max_aw_{1.0};
  double dt_{0.1};
  double goal_tol_{0.10};

  double last_output_v_{0.0};
  double last_output_w_{0.0};
  double last_a_{0.0};
  double last_alpha_{0.0};

  double last_cost_{0.0};
  double last_solve_ms_{0.0};
};

}  // namespace controllers
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION__CONTROLLERS__NMPC_CONTROLLER_HPP_
