#include <gtest/gtest.h>
#include "rosiwit_navigation/nav_core/planning_attempts.hpp"

namespace
{
using namespace rosiwit_navigation::core;

struct Planner : IPlannerStrategy
{
  bool initialize(const PlannerConfig &) override { return true; }
  void setCostmap(const Costmap & cm) override
  {
    maps.push_back(&cm);
    inflation_radii.push_back(radius);
    if (on_prepare) { on_prepare(); }
  }
  void setRobotRadius(double r) override { radius = r; }
  void setRobotFootprint(const Footprint & fp) override { footprint = fp; }
  bool supportsFootprint() const override { return use_footprint; }
  Result<Path> plan(const Pose2D &, const Pose2D &) override
  {
    ++attempts;
    if (throw_at == attempts) { throw std::runtime_error("planner exception"); }
    if (success_at == attempts) { return Result<Path>::ok(Path{}); }
    return Result<Path>::error(ErrorCode::PLANNING_FAILED, "blocked");
  }
  void planAsync(const Pose2D &, const Pose2D &,
                 std::function<void(const Result<Path> &)>) override {}
  void cancel() override {}
  bool isPlanning() const override { return false; }
  std::string getName() const override { return "probe"; }
  std::string getVersion() const override { return "1"; }
  void reset() override {}

  double radius = 0;
  bool use_footprint = true;
  int attempts = 0, success_at = 0, throw_at = 0;
  Footprint footprint;
  std::vector<double> inflation_radii;
  std::vector<const Costmap *> maps;
  std::function<void()> on_prepare;
};

struct PlanningAttempts : testing::Test
{
  Planner primary, fallback;
  bool cancelled = false;
  Costmap snapshot{};
  const Footprint tight{{.1, .1}, {.1, -.1}, {-.1, 0}};
  const Footprint full{{.2, .2}, {.2, -.2}, {-.2, 0}};

  PlanOutcome runPlan()
  {
    return planOnSnapshot(primary, &fallback, snapshot, {}, {}, tight, full, .21, .51,
                          [this] { return cancelled; });
  }
};

TEST_F(PlanningAttempts, PrimarySuccessLeavesFallbackCold)
{
  primary.success_at = 1;
  EXPECT_EQ(PlanStage::Primary, runPlan().stage);
  EXPECT_EQ(1u, primary.maps.size());
  EXPECT_TRUE(fallback.maps.empty());
}

TEST_F(PlanningAttempts, TightRetryUsesSameMapAndRestoresFootprint)
{
  primary.success_at = 2;
  EXPECT_EQ(PlanStage::TightFootprint, runPlan().stage);
  EXPECT_EQ(1u, primary.maps.size());
  EXPECT_EQ(full, primary.footprint);
  EXPECT_TRUE(fallback.maps.empty());
}

TEST_F(PlanningAttempts, RadiusIsAppliedBeforeInflationOnEachAttempt)
{
  fallback.success_at = 2;
  EXPECT_EQ(PlanStage::OuterRadius, runPlan().stage);
  EXPECT_EQ((std::vector<double>{.21, .51}), fallback.inflation_radii);
  EXPECT_EQ((std::vector<const Costmap *>{&snapshot, &snapshot}), fallback.maps);
  fallback.success_at = 3;
  EXPECT_EQ(PlanStage::InnerRadius, runPlan().stage);
  EXPECT_EQ(.21, fallback.inflation_radii.back());
}

TEST_F(PlanningAttempts, CancellationDuringSetupSkipsSearch)
{
  primary.on_prepare = [&] { cancelled = true; };
  EXPECT_EQ(PlanStage::Cancelled, runPlan().stage);
  EXPECT_EQ(0, primary.attempts);
  EXPECT_TRUE(fallback.maps.empty());
}

TEST_F(PlanningAttempts, FallbackSetupCanBeCancelled)
{
  fallback.on_prepare = [&] { cancelled = true; };
  EXPECT_EQ(PlanStage::Cancelled, runPlan().stage);
  EXPECT_EQ(0, fallback.attempts);
}

TEST_F(PlanningAttempts, ExceptionInRetryRestoresFootprint)
{
  primary.throw_at = 2;
  EXPECT_THROW(runPlan(), std::runtime_error);
  EXPECT_EQ(full, primary.footprint);
  EXPECT_TRUE(fallback.maps.empty());
}
}  // namespace
