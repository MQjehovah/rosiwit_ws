#include <gtest/gtest.h>
#include "rosiwit_navigation/nav_core/coverage_grid.hpp"
#include "rosiwit_navigation/nav_core/edge_cleaning.hpp"
#include "rosiwit_navigation/nav_core/cleaning_motion.hpp"
#include "rosiwit_navigation/nav_core/cleaning_supervision.hpp"
#include "mppi_sampler.hpp"
#include <thread>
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
  cfg.quality_feedback=true;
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

TEST(Cleaning, CommandExpiryAndWheelDynamics) {
  EXPECT_TRUE(freshCommand(3,3,100,699,.6));
  EXPECT_FALSE(freshCommand(3,3,100,700,.6));
  EXPECT_FALSE(freshCommand(2,3,100,101,.6));
  EXPECT_FALSE(freshCommand(3,3,100,99,.6));
  WheelEnvelope wheels;
  double last[2]{}, accel[2]{};
  for (int k=0;k<160;++k) {
    double v=k<80 ? .5 : -.25, w=k<80 ? 1. : -.4;
    wheels.project(.5,.55,.6,2,.05,v,w);
    for (int i=0;i<2;++i) {
      double u=v+(i?1:-1)*.25*w;
      double a=(u-last[i])/.05;
      ASSERT_LE(std::fabs(u),.550001);
      ASSERT_LE(std::fabs(a),.600001);
      ASSERT_LE(std::fabs(a-accel[i]),.100001) << k;
      last[i]=u;
      accel[i]=a;
    }
    wheels.applied(.5,.05,v,w);
  }
  double v=0,w=0;
  wheels.project(.5,.55,.6,2,.05,v,w);
  EXPECT_EQ(v,0); EXPECT_EQ(w,0);
  wheels.applied(.5,.05,0,0);
  v=.3;
  wheels.project(.5,.55,.6,2,.05,v,w);
  EXPECT_NEAR(v,.005,1e-7);
  wheels.project(0,.55,.6,2,.05,v,w);
  EXPECT_EQ(v,0);
}

TEST(Cleaning, SweepChecksCornerBetweenEndpointsAndUnknown) {
  CoverageConfig c;
  c.front=.55; c.rear=.2; c.half_width=.15;
  auto g=gridFor(c);
  Pose2D a(2,2,0),b(2,2,M_PI/2);
  for (int cost : {100,-1}) {
    std::vector<int8_t> map(8000,0);
    map[47*100+47]=cost;
    g.updateStaticObstacles(map);
    EXPECT_TRUE(g.sweptClear(a,a));
    EXPECT_TRUE(g.sweptClear(b,b));
    EXPECT_FALSE(g.sweptClear(a,b));
    EXPECT_FALSE(g.sweptClear(b,a));
  }
  g.updateStaticObstacles(std::vector<int8_t>(8000,0));
  EXPECT_TRUE(g.sweptClear(a,b));
  g.updateDynamicObstacles({{2.38,2.38,0}});
  EXPECT_FALSE(g.sweptClear(a,b));
  EXPECT_FALSE(g.sweptClear(a,{4.8,2,0}));
}

TEST(Cleaning, RoutingSwitchMatrixAndLegIdentity) {
  for (int mask=0;mask<16;++mask) {
    SCOPED_TRACE(mask);
    CoverageConfig cfg;
    cfg.tool_width=.4; cfg.tool_offset_y=.04;
    cfg.turn_radius=.7; cfg.headland_width=.8;
    cfg.smooth_turns=mask&1; cfg.optimize_order=mask&2;
    cfg.skip_rows=mask&4; cfg.compensate_tool=mask&8;
    auto grid=gridFor(cfg);
    std::vector<Pose2D> route;
    std::vector<CleaningLeg> legs;
    ASSERT_TRUE(grid.buildRoute({1,1,0},route,&legs));
    ASSERT_EQ(legs.size(),route.size());
    EXPECT_GT(std::count(legs.begin(),legs.end(),CleaningLeg::Sweep),0);
    EXPECT_GT(std::count(legs.begin(),legs.end(),CleaningLeg::Edge),0);
    for (const auto & p:route) ASSERT_TRUE(grid.contains(p));
    if (mask==1) {
      auto it=std::find(legs.begin(),legs.end(),CleaningLeg::Turn);
      ASSERT_NE(it,legs.end());
      size_t i=it-legs.begin();
      ASSERT_GE(i,1u);
      EXPECT_LT(std::fabs(std::remainder(route[i].theta-route[i-1].theta,2*M_PI)),.01);
    }
  }
}

TEST(Cleaning, CandidateVotesBudgetAndExplicitReinspection) {
  InspectionVotes votes;
  Pose2D p(2,2,0);
  EXPECT_FALSE(votes.observe(p,1,1,.05));
  EXPECT_FALSE(votes.observe(p,1,1,.05));
  EXPECT_FALSE(votes.observe(p,1,1.1,.05));
  EXPECT_FALSE(votes.observe(p,1,.9,.05));
  EXPECT_TRUE(votes.observe(p,1,1.2,.05));
  EXPECT_FALSE(votes.observe(p,1,3,.05));
  EXPECT_FALSE(votes.observe(p,2,3.1,.05));
  CoverageConfig cfg;
  cfg.recovery_width=.4; cfg.resweep_dirt=true;
  cfg.retry_limit=1;
  auto disabled=gridFor(cfg);
  disabled.updateCovered(p);
  EXPECT_FALSE(disabled.observeDefect(p,false));
  cfg.quality_feedback=true;
  auto g=gridFor(cfg);
  g.updateCovered(p);
  EXPECT_TRUE(g.observeDefect(p,false));
  EXPECT_FALSE(g.confirmClean(p));
  EXPECT_FALSE(g.observeDefect({2.1,2,0},false));
  g.updateCovered(p);
  EXPECT_EQ(g.cleaningStats().unresolved,2u);
  EXPECT_TRUE(g.confirmClean(p));
  EXPECT_EQ(g.cleaningStats().verified,1u);
  EXPECT_EQ(g.cleaningStats().retries,1u);
  EXPECT_FALSE(g.observeDefect(p,true));
  EXPECT_FALSE(g.confirmClean(p));
  EXPECT_EQ(g.cleaningStats().verified,0u);
}

TEST(Cleaning, RetryBudgetDoesNotConsumePrimaryCoverage) {
  CoverageConfig c;
  c.quality_feedback = c.resweep_dirt = true;
  auto g = gridFor(c);
  Pose2D p(2,2,0);
  g.updateCovered(p);
  const size_t primary = g.stats().uncovered;
  ASSERT_TRUE(g.observeDefect(p,false));
  EXPECT_EQ(g.stats().retry_uncovered,1u);
  EXPECT_EQ(g.stats().uncovered,primary+1);
  EXPECT_FALSE(g.observeDefect(p,true));
  EXPECT_EQ(g.stats().retry_uncovered,0u);
  EXPECT_EQ(g.stats().uncovered,primary);
  EXPECT_EQ(g.cleaningStats().wet_alerts,1u);
  EXPECT_FALSE(g.observeDefect(p,false));
}

TEST(Cleaning, SwingFeedbackChangesRecoveredStrip) {
  CoverageConfig c;
  c.recovery_width=.4; c.recovery_arm=.35;
  auto a=gridFor(c),b=a;
  a.updateTools({2,2,0},{true,true,true,false});
  b=a;
  a.updateTools({2,2,0},{true,false,false,true,0});
  b.updateTools({2,2,0},{true,false,false,true,M_PI/2});
  EXPECT_GT(a.cleaningStats().collected,b.cleaningStats().collected);
}

TEST(Cleaning, EdgeRequiresDistinctScansAndExitsGap) {
  EdgeSupervisor e;
  EXPECT_FALSE(e.update(1,1,true,0,.4));
  EXPECT_FALSE(e.update(1.01,1,true,0,.4));
  EXPECT_FALSE(e.update(1.1,1.1,true,0,.4));
  EXPECT_TRUE(e.update(1.2,1.2,true,0,.4));
  EXPECT_FALSE(e.update(1.3,1.3,true,.7,.4));
  EXPECT_EQ(e.phase(),EdgePhase::Corner);
  EXPECT_FALSE(e.update(1.4,1.4,true,.7,.4));
  EXPECT_TRUE(e.update(1.5,1.5,true,.7,.4));
  EXPECT_FALSE(e.update(1.6,1.6,false,0,.4));
  EXPECT_EQ(e.phase(),EdgePhase::Gap);
  EXPECT_FALSE(e.update(2.1,2.1,true,0,.4));
  EXPECT_EQ(e.phase(),EdgePhase::Exit);
}

TEST(Cleaning, ProgressAndSamplingSwitchesAreIndependent) {
  for (int mask=0;mask<4;++mask) {
    SCOPED_TRACE(mask);
    ControllerConfig c;
    c.control_dt=c.mppi_dt=.1;
    c.max_linear_velocity=.4; c.max_angular_velocity=1;
    c.max_accel_x=.5; c.max_accel_theta=1;
    c.nmpc_continuous_progress=mask&1;
    c.nmpc_contouring=mask&2;
    rosiwit_navigation::controllers::NmpcController n;
    ASSERT_TRUE(n.initialize(c));
    n.setPath(reference());
    Pose2D p(0,.03,0);
    VelocityCommand v;
    for (int i=0;i<200 && !n.isGoalReached(p);++i) {
      v=n.computeVelocityCommand(p,v);
      ASSERT_TRUE(std::isfinite(v.linear_x+v.angular_z));
      p.x+=.1*v.linear_x*std::cos(p.theta);
      p.y+=.1*v.linear_x*std::sin(p.theta);
      p.theta+=.1*v.angular_z;
      n.appliedCommand(v,.1);
    }
    EXPECT_TRUE(n.isGoalReached(p)) << p.x;
    c.mppi_increment_sampling=mask&1;
    c.mppi_smooth_weight=mask&2 ? .1 : 0.;
    rosiwit_navigation::controllers::MppiController m;
    ASSERT_TRUE(m.initialize(c));
    m.setPath(reference());
    const auto cmd=m.computeVelocityCommand({0,0,0},{});
    EXPECT_GT(cmd.linear_x,0);
    EXPECT_LE(cmd.linear_x,.050001);
    EXPECT_LE(std::fabs(cmd.angular_z),.100001);
  }
}

TEST(Cleaning, AsyncMppiExpiresAndPreservesFreshObstacles) {
  ControllerConfig cfg;
  cfg.mppi_dt=.1; cfg.mppi_samples=32;
  rosiwit_navigation::controllers::MppiController live;
  rosiwit_navigation::controllers::MppiSampler worker;
  ASSERT_TRUE(live.initialize(cfg));
  live.setPath(reference());
  CostmapGrid local;
  local.info.width=160; local.info.height=100;
  local.info.origin.position.x=-2.; local.info.origin.position.y=-2.;
  local.info.resolution=.05;
  local.data.assign(16000,0);
  live.setLocalCostmap(local);
  Pose2D pose(0,0,0);
  VelocityCommand cmd;
  auto poll=[&](int gen,int layout,int now) {
    return worker.poll(live,pose,{},gen,layout,now,10.,.2,cmd);
  };
  auto ready=[&](int gen,int layout,int now) {
    for (int i=0;i<500;++i) {
      if (poll(gen,layout,now)) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
  };
  EXPECT_FALSE(poll(1,5,1000));
  ASSERT_TRUE(ready(1,5,1010));
  EXPECT_GT(cmd.linear_x,0);
  EXPECT_TRUE(worker.clear(live,pose,cmd,.2));
  EXPECT_FALSE(poll(1,5,1200));
  EXPECT_FALSE(poll(2,5,1201));
  ASSERT_TRUE(ready(2,5,1210));
  EXPECT_FALSE(poll(2,6,1211));
  local.data[40*160+40]=100;
  live.setLocalCostmap(local);
  ASSERT_TRUE(ready(2,6,1220));
  EXPECT_FALSE(worker.clear(live,pose,cmd,.2));
  live.setPath(reference());
  EXPECT_FALSE(poll(2,6,1221));
}

}
