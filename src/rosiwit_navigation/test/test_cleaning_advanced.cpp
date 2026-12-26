#include <gtest/gtest.h>
#include "rosiwit_navigation/nav_core/coverage_grid.hpp"
#include "rosiwit_navigation/nav_core/edge_cleaning.hpp"
#include "rosiwit_navigation/nav_core/cleaning_motion.hpp"
#include "mppi_controller.hpp"
#include "nmpc_controller.hpp"
#include "rosiwit_navigation/nav_core/rear_inspection.hpp"
#include <limits>

namespace {
using namespace rosiwit_navigation::core;

CoverageGrid gridFor(CoverageConfig cfg) {
  CoverageGrid g;
  CostmapGridInfo info{};
  info.width = 100; info.height = 80; info.resolution = 0.05;
  EXPECT_TRUE(g.initialize(info, {{0,0,0},{5,0,0},{5,4,0},{0,4,0}},cfg));
  g.updateStaticObstacles(std::vector<int8_t>(8000,0));
  return g;
}

TEST(Cleaning, FeedbackAndDiscontinuity) {
  CoverageConfig cfg;
  cfg.tool_width = .2;
  cfg.tool_offset_x = .38;
  auto grid = gridFor(cfg);
  grid.updateTools({1,1,0},{true,false,false,false});
  EXPECT_EQ(grid.stats().covered,0u);
  grid.updateTools({1,1,0},{true,true,false,false});
  const size_t first = grid.stats().covered;
  EXPECT_GT(first,0u);
  grid.updateTools({2,1,0},{});
  grid.updateTools({3,1,0},{true,true,false,false});
  EXPECT_EQ(grid.stats().covered,2*first);
  grid.updateTools({3,1,M_PI},{true,true,false,false});
  EXPECT_GT(grid.stats().covered,4*first);
}

TEST(Cleaning, WetWorkIsOrderedAndCannotBeAutoResprayed) {
  CoverageConfig cfg;
  cfg.recovery_width=.62; cfg.recovery_x=-.22;
  cfg.tool_offset_x=.38; cfg.tool_width=.5;
  cfg.resweep_dirt=true;
  auto grid = gridFor(cfg);
  const Pose2D here(1,1,0);
  grid.updateTools({1.6,1,0},{true,false,false,true});
  grid.updateTools(here,{true,true,true,false});
  const size_t n=grid.cleaningStats().pending;
  EXPECT_GT(n,0u);
  EXPECT_EQ(grid.cleaningStats().collected,0u);
  grid.updateTools(here,{true,false,false,true});
  grid.updateTools({2,1,0},{true,false,false,true});
  EXPECT_EQ(grid.cleaningStats().pending,0u);
  EXPECT_EQ(grid.cleaningStats().collected,n);
  grid.updateTools(here,{true,true,true,false});
  EXPECT_EQ(grid.cleaningStats().pending,n);
  EXPECT_EQ(grid.cleaningStats().collected,0u);
  EXPECT_FALSE(grid.observeDefect({1.38,1,0},true));
  EXPECT_FALSE(grid.observeDefect({1.38,1,0},false));
  EXPECT_EQ(grid.cleaningStats().wet_alerts,1u);
}

TEST(Cleaning, DirtRetryBoundedAndWaterNeverRetries) {
  CoverageConfig cfg;
  cfg.quality_feedback=true;
  cfg.resweep_dirt=true;
  auto grid = gridFor(cfg);
  Pose2D spot(2,2,0);
  EXPECT_FALSE(grid.observeDefect(spot,false));
  grid.updateCovered(spot);
  auto before=grid.stats().covered;
  EXPECT_TRUE(grid.observeDefect(spot,false));
  EXPECT_EQ(grid.stats().covered+1,before);
  grid.updateCovered(spot);
  EXPECT_FALSE(grid.observeDefect(spot,false));
  EXPECT_EQ(grid.cleaningStats().retries,1u);
  EXPECT_FALSE(grid.observeDefect({2.1,2,0},true));
  EXPECT_FALSE(grid.observeDefect({2.1,2,0},false));
  EXPECT_FALSE(grid.observeDefect({1e100,2,0},true));
  EXPECT_EQ(grid.stats().covered,before);
}

TEST(Cleaning, EdgeUsesToolAndRespectsBody) {
  EdgeCleaningConfig c;
  c.body={{-.25,.338},{.644,.338},{.644,-.338},{-.25,-.338}};
  c.min_clearance=.03; c.tool_radius=.4; c.predictive=true;
  for (int side : {-1,1}) {
    EdgeCleaningState st;
    auto run = [&](double y) {
      return computeEdgeCommand({},side,{{-.3,side*y},{0.,side*y},{.3,side*y}},1,c,st);
    };
    auto ok=run(.45);
    EXPECT_TRUE(ok.tracking);
    EXPECT_NEAR(ok.gap,.05,1e-6);
    EXPECT_NEAR(ok.command.angular_z,0,1e-6);
    EXPECT_GT(side*run(.58).command.angular_z,0);
    EXPECT_FALSE(run(.36).tracking);
    EXPECT_FALSE(run(std::numeric_limits<double>::quiet_NaN()).tracking);
  }
}

TEST(Cleaning, WheelLimitWrapAndHysteresis) {
  EXPECT_EQ(CleaningMotion::ticks(1,0xffffffffU),2);
  EXPECT_EQ(CleaningMotion::ticks(0xffffffffU,1),-2);
  CleaningMotion m;
  for (int i=0;i<3;++i) m.observe(i*.1,.6,0,0,.3,0);
  EXPECT_TRUE(m.limited());
  for (int i=0;i<12;++i) m.observe(.2,0,0,0,.3,0);
  EXPECT_TRUE(m.limited());
  for (int i=3;i<13;++i) m.observe(i*.1,0,0,0,.3,0);
  EXPECT_FALSE(m.limited());
  double v=.4, w=1;
  limitWheels(.5,.5,v,w);
  EXPECT_NEAR(v+.25*w,.5,1e-8);
  EXPECT_NEAR(w/v,2.5,1e-8);
}

TEST(Cleaning, SlowTravelIsNotTurnAndBlockFollowsProgress) {
  EXPECT_FALSE(turnEvent({0,0,0},{.03,0,0}));
  EXPECT_TRUE(turnEvent({0,0,0},{0,0,1.57}));
  std::vector<Pose2D> route;
  for (int i=0;i<100;++i) route.emplace_back(i*.1,0,0);
  EXPECT_EQ(obstructionIndex(route,{6.5,0,0},64,.45),70u);
}

TEST(Cleaning, RearImageCandidatesRejectTruncationAndGradients) {
  const size_t width=80, stride=84, height=60;
  std::vector<uint8_t> image(stride*height);
  for (size_t i=0;i<image.size();++i) image[i]=100+i%stride;
  EXPECT_TRUE(inspectFloor(image,width,height,stride,30,12).empty());
  for (size_t y=10;y<52;++y) {
    for (size_t x=24;x<27;++x) image[y*stride+x]=230;
    if (y<15) for (size_t x=52;x<57;++x) image[y*stride+x]=30;
  }
  auto candidates=inspectFloor(image,width,height,stride,30,12);
  ASSERT_EQ(candidates.size(),2u);
  EXPECT_TRUE(candidates.front().streak);
  EXPECT_FALSE(candidates.back().streak);
  image.pop_back();
  EXPECT_TRUE(inspectFloor(image,width,height,stride,30,12).empty());
}

TEST(Cleaning, HeadlandRoutesKeepAllRows) {
  CoverageConfig cfg;
  cfg.tool_width=.45; cfg.overlap=.05;
  cfg.turn_radius=.6; cfg.headland_width=.6;
  cfg.skip_rows=true;
  auto grid=gridFor(cfg);
  std::vector<Pose2D> route;
  ASSERT_TRUE(grid.buildRoute({1,1,0},route));
  ASSERT_GT(route.size(),50u);
  for (const auto & p:route) {
    EXPECT_TRUE(std::isfinite(p.x+p.y+p.theta));
    EXPECT_TRUE(grid.contains(p));
    grid.updateCovered(p);
  }
  EXPECT_GT(grid.stats().coverageRate(),.6);
}

Path reference() {
  Path p;
  for (int i=0;i<=60;++i) {
    PathPoint pt(Pose2D(i*.05,0,0)); pt.velocity_x=.32;
    p.points.push_back(pt);
  }
  return p;
}

TEST(Cleaning, ToolAndProgressClosedLoopAndTimeout) {
  ControllerConfig c;
  c.nmpc_tool_weight=30; c.tool_x=.38; c.tool_y=.1;
  c.nmpc_contouring=true; c.nmpc_wheel_jerk_weight=.001;
  c.control_dt=.1; c.max_linear_velocity=.4; c.max_angular_velocity=1;
  rosiwit_navigation::controllers::NmpcController n;
  EXPECT_FALSE(n.initialize(c));
  c.drive_track=.467;
  ASSERT_TRUE(n.initialize(c));
  n.setPath(reference());
  VelocityCommand v;
  Pose2D p(0,.08,.05);
  for (int k=0;k<180 && !n.isGoalReached(p);++k) {
    v=n.computeVelocityCommand(p,v);
    ASSERT_TRUE(std::isfinite(v.linear_x+v.angular_z));
    p.x+=.1*v.linear_x*std::cos(p.theta);
    p.y+=.1*v.linear_x*std::sin(p.theta);
    p.theta+=.1*v.angular_z;
    n.appliedCommand(v,.1);
  }
  EXPECT_TRUE(n.isGoalReached(p));
  EXPECT_LT(std::fabs(p.y+.38*std::sin(p.theta)),.04);
  c.nmpc_budget_ms=1e-8;
  ASSERT_TRUE(n.initialize(c));
  n.reset(); n.setPath(reference());
  v=n.computeVelocityCommand({0,0,0},{.2,0,0});
  EXPECT_TRUE(n.hardStopRequested());
  EXPECT_DOUBLE_EQ(v.linear_x,0);
}

TEST(Cleaning, SmoothSamplingRespectsFirstStep) {
  ControllerConfig c;
  c.mppi_smooth_weight=.1; c.mppi_dt=.1;
  c.max_linear_velocity=.4; c.max_angular_velocity=1;
  c.max_accel_x=.5; c.max_accel_theta=1;
  rosiwit_navigation::controllers::MppiController m;
  ASSERT_TRUE(m.initialize(c));
  m.setPath(reference());
  const auto cmd=m.computeVelocityCommand({0,0,0},{});
  EXPECT_GT(cmd.linear_x,0);
  EXPECT_LE(cmd.linear_x,.05+1e-8);
  EXPECT_LE(std::fabs(cmd.angular_z),.1+1e-8);
}
}
