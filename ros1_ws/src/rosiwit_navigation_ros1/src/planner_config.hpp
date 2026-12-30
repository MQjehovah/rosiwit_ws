#pragma once

#include <string>
#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation_ros1 {

// Single place that maps node parameters onto the planner config so every
// planner instance (initial, profile switch, fallback/recovery) gets the same
// weighted-search and motion settings.
inline rosiwit_navigation::core::PlannerConfig makePlannerConfig(
    const std::string & name,
    bool allow_reverse,
    int max_iterations,
    double timeout,
    double max_reverse_distance,
    double start_relax_radius,
    double turn_step_deg,
    double goal_tolerance,
    double heuristic_weight,
    bool reverse_only = false,
    double resolution = 0.05)
{
  rosiwit_navigation::core::PlannerConfig cfg;
  cfg.name = name;
  cfg.resolution = resolution;
  cfg.max_iterations = max_iterations;
  cfg.timeout = timeout;
  cfg.allow_reverse = allow_reverse;
  cfg.max_reverse_distance = max_reverse_distance;
  cfg.reverse_only = reverse_only;
  cfg.start_relax_radius = start_relax_radius;
  cfg.turn_step_deg = turn_step_deg;
  cfg.goal_tolerance = goal_tolerance;
  cfg.heuristic_weight = heuristic_weight;
  return cfg;
}

}  // namespace rosiwit_navigation_ros1
