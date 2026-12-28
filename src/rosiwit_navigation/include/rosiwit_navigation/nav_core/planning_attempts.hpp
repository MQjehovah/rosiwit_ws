#pragma once

#include "rosiwit_navigation/nav_core/i_planner.hpp"

namespace rosiwit_navigation
{
namespace core
{

enum class PlanStage { Primary, TightFootprint, InnerRadius, OuterRadius, Cancelled };

struct PlanOutcome
{
  Result<Path> result;
  PlanStage stage;
  std::string primary_error;
};

// Run on the planning worker. One immutable request snapshot is used throughout.
// The caller still checks the resulting path against the real robot footprint.
inline PlanOutcome planOnSnapshot(
    IPlannerStrategy & planner, IPlannerStrategy * fallback, const Costmap & snapshot,
    const Pose2D & start, const Pose2D & goal, const Footprint & tight, const Footprint & full,
    double inner, double outer, const std::function<bool()> & cancelled)
{
  const auto stopped = []() -> PlanOutcome {
    return {Result<Path>::error(ErrorCode::PLANNING_FAILED, "planning cancelled"),
            PlanStage::Cancelled, {}};
  };
  if (cancelled()) { return stopped(); }
  planner.setCostmap(snapshot);
  if (cancelled()) { return stopped(); }
  auto primary = planner.plan(start, goal);
  if (cancelled()) { return stopped(); }
  if (primary.is_ok()) { return {std::move(primary), PlanStage::Primary, {}}; }

  if (planner.supportsFootprint() && tight.size() >= 3) {
    // Always restore the safety margin, including on cancellation or an exception.
    struct RestoreFootprint
    {
      IPlannerStrategy & planner;
      const Footprint & full;
      ~RestoreFootprint() { planner.setRobotFootprint(full); }
    } restore{planner, full};
    planner.setRobotFootprint(tight);
    if (cancelled()) { return stopped(); }
    auto retry = planner.plan(start, goal);
    if (cancelled()) { return stopped(); }
    if (retry.is_ok()) { return {std::move(retry), PlanStage::TightFootprint, {}}; }
  }
  if (!fallback) { return {std::move(primary), PlanStage::Primary, {}}; }

  // AStarPlanner inflates at setCostmap time. A new radius must be applied
  // before inflation, even when retrying with exactly the same snapshot.
  if (cancelled()) { return stopped(); }
  if (!tight.empty()) { fallback->setRobotFootprint(full); }
  fallback->setRobotRadius(inner);
  fallback->setCostmap(snapshot);
  if (cancelled()) { return stopped(); }
  auto first = fallback->plan(start, goal);
  if (cancelled()) { return stopped(); }
  if (!first.is_ok() && outer > 1e-3 && outer != inner) {
    fallback->setRobotRadius(outer);
    fallback->setCostmap(snapshot);
    if (cancelled()) { return stopped(); }
    auto second = fallback->plan(start, goal);
    if (cancelled()) { return stopped(); }
    if (second.is_ok()) {
      return {std::move(second), PlanStage::OuterRadius, primary.error_message()};
    }
  }
  return {std::move(first), PlanStage::InnerRadius, primary.error_message()};
}

}  // namespace core
}  // namespace rosiwit_navigation
