#include <gtest/gtest.h>
#include <chrono>
#include <iostream>
#include "rosiwit_navigation/nav_core/cleaning_motion.hpp"
#include "rosiwit_navigation/nav_core/coverage_grid.hpp"
#include "rosiwit_navigation/nav_core/edge_transitions.hpp"
#include "rosiwit_navigation/nav_core/rear_inspection.hpp"
#include "nmpc_controller.hpp"

namespace {
using namespace rosiwit_navigation::core;
using rosiwit_navigation::controllers::NmpcController;

CoverageGrid grid(CoverageConfig cfg)
{
  CoverageGrid g;
  CostmapGridInfo info{};
  info.width=100; info.height=80; info.resolution=.05;
  EXPECT_TRUE(g.initialize(info,{{0,0,0},{5,0,0},{5,4,0},{0,4,0}},cfg));
  g.updateStaticObstacles(std::vector<int8_t>(8000,0));
  return g;
}

Path path(bool bend)
{
  Path path;
  auto add=[&](double x,double y,double yaw) {
    PathPoint pt(Pose2D(x,y,yaw));
    pt.velocity_x=.32;
    path.points.push_back(pt);
  };
  for (int i=0;i<=40;++i) add(i*.05,0,0);
  if (bend) {
    for (int i=1;i<=40;++i) {
      double a=i*M_PI/40;
      add(2+.6*std::sin(a),.6*(1-std::cos(a)),a);
    }
    for (int i=1;i<=40;++i) add(2-i*.05,1.2,M_PI);
  }
  return path;
}

TEST(JointProgress, ClosedLoopAndWheelMetrics)
{
  for (double weight : {.001,.02}) for (int joint : {0,1}) for (int bend : {0,1}) {
    SCOPED_TRACE(joint*2+bend);
    ControllerConfig c;
    c.nmpc_continuous_progress=true; c.nmpc_joint_progress=joint;
    c.max_linear_velocity=.4; c.max_angular_velocity=1.;
    c.max_accel_x=.5; c.max_accel_theta=1.;
    c.control_dt=.1; c.nmpc_tool_weight=20.; c.tool_x=.32;
    c.drive_track=.467; c.nmpc_wheel_jerk_weight=weight;
    NmpcController n;
    ASSERT_TRUE(n.initialize(c));
    const auto p=path(bend);
    n.setPath(p);
    Pose2D pose(0,.04,0);
    VelocityCommand v;
    std::vector<double> jerk, errors, times;
    int late=0;
    double prior_wheel[2]{}, prior_acc[2]{};
    int k=0;
    for (;k<400 && !n.isGoalReached(pose);++k) {
      const auto t=std::chrono::steady_clock::now();
      auto u=n.computeVelocityCommand(pose,v);
      const auto ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count();
      times.push_back(ms);
      if (ms>1000*c.control_dt) ++late;
      ASSERT_TRUE(std::isfinite(u.linear_x+u.angular_z));
      ASSERT_LE(std::fabs(u.linear_x),.4);
      for (int j=0;j<2;++j) {
        double wheel=u.linear_x+(j?1:-1)*.5*c.drive_track*u.angular_z;
        double a=(wheel-prior_wheel[j])/c.control_dt;
        jerk.push_back(std::fabs(a-prior_acc[j])/c.control_dt);
        prior_wheel[j]=wheel; prior_acc[j]=a;
      }
      // Use the original geometry. The controller can resample the path.
      const auto & ref=std::min_element(p.points.begin(),p.points.end(),
          [&](const auto & a,const auto & b) {
            return a.pose.distanceTo(pose)<b.pose.distanceTo(pose);
          })->pose;
      errors.push_back(std::fabs((pose.y-ref.y)*std::cos(ref.theta)-
        (pose.x-ref.x)*std::sin(ref.theta)+c.tool_x*std::sin(pose.theta-ref.theta)));
      pose.x+=.1*u.linear_x*std::cos(pose.theta);
      pose.y+=.1*u.linear_x*std::sin(pose.theta);
      pose.theta+=.1*u.angular_z;
      n.appliedCommand(u,.1);
      v=u;
    }
    auto p95=[](std::vector<double> & data) {
      std::sort(data.begin(),data.end());
      return data.at(size_t(.95*(data.size()-1)));
    };
    std::cout<<"weight="<<weight<<" joint="<<joint<<" bend="<<bend<<" seconds="<<.1*k
             <<" jerk95="<<p95(jerk)<<" brush95="<<p95(errors)
             <<" compute_ms95="<<p95(times)<<" late="<<late<<"/"<<k<<"\n";
    EXPECT_TRUE(n.isGoalReached(pose))<<pose.x<<","<<pose.y<<" "<<n.getDiagnostics();
    EXPECT_LT(p95(errors),.15);
  }
}

TEST(JointProgress, NoVirtualCreditAndFailClosed)
{
  ControllerConfig c;
  c.nmpc_joint_progress=true;
  NmpcController n;
  ASSERT_TRUE(n.initialize(c));
  n.setPath(path(false));
  for (int i=0;i<10;++i) n.computeVelocityCommand({},{});
  EXPECT_DOUBLE_EQ(n.getProgress(),0.);
  ObstacleArray obs(1);
  obs[0].x=.15; obs[0].radius=.1;
  n.setObstacles(obs);
  EXPECT_EQ(n.computeVelocityCommand({},{}).linear_x,0.);
  EXPECT_TRUE(n.hardStopRequested());
  n.setObstacles({});
  c.nmpc_budget_ms=1e-8;
  ASSERT_TRUE(n.initialize(c));
  n.setPath(path(false));
  EXPECT_EQ(n.computeVelocityCommand({},{}).linear_x,0.);
  EXPECT_TRUE(n.hardStopRequested());
}

TEST(JointOrder, ExactAgainstEnumeration)
{
  std::vector<Traversal> opts;
  for (size_t i=0;i<4;++i) {
    Pose2D a(i*.3,i%2,0),b(i*.3,2+i%2,0);
    opts.push_back({i,{{a,b}},.1*i});
    opts.push_back({i,{{b,a}},.3*i});
  }
  auto link=[](Pose2D a, Pose2D b){ return a.distanceTo(b); };
  double cost=0, brute=1e9;
  const auto order=chooseTraversals({},4,opts,link,[]{return false;},cost);
  ASSERT_EQ(order.size(),4u);
  std::vector<size_t> permutation{0,1,2,3};
  do {
    for (unsigned mask=0;mask<16;++mask) {
      Pose2D p{};
      double score=0;
      for (auto i : permutation) {
        const auto & t=opts[2*i+((mask>>i)&1)];
        score+=link(p,t.rows.front().first)+t.internal;
        p=t.rows.back().second;
      }
      brute=std::min(brute,score);
    }
  } while (std::next_permutation(permutation.begin(),permutation.end()));
  EXPECT_NEAR(cost,brute,1e-8);
  EXPECT_TRUE(chooseTraversals({},4,opts,link,[]{return true;},cost).empty());
  EXPECT_TRUE(chooseTraversals({},10,opts,link,[]{return false;},cost).empty());
}

TEST(JointOrder, RouteAndTimeoutFallback)
{
  for (int mode : {0,1,2,3}) {
    CoverageConfig c;
    c.turn_radius=.7; c.headland_width=.8; c.tool_width=.4;
    c.tool_offset_y=.03; c.compensate_tool=true; c.recovery_width=.45;
    c.joint_order=mode>=2; c.order_budget_ms=mode==3 ? 0. : 1000.;
    c.skip_rows=mode==1;
    auto g=grid(c);
    OrderReport r;
    std::vector<Pose2D> route;
    std::vector<CleaningLeg> legs;
    ASSERT_TRUE(g.buildRoute({1,1,0},route,&legs,&r));
    EXPECT_EQ(route.size(),legs.size());
    EXPECT_EQ(r.selected,mode==2);
    EXPECT_EQ(r.timeout,mode==3);
    EXPECT_EQ(r.fallback,mode==3);
    double transit=0., distance=0.;
    int sample=0;
    std::vector<int> seen(8000,-1), passes(8000);
    // Count entries into each cell, not the number of overlapping control ticks.
    auto stamp=[&](double x,double y,double h) {
      x-=c.tool_offset_y*std::sin(h);
      y+=c.tool_offset_y*std::cos(h);
      ++sample;
      for (int j=0;j<80;++j) for (int k=0;k<100;++k) {
        const double dx=(k+.5)*.05-x, dy=(j+.5)*.05-y;
        if (dx*dx+dy*dy>.25*c.tool_width*c.tool_width) continue;
        const int id=j*100+k;
        if (seen[id]!=sample-1) ++passes[id];
        seen[id]=sample;
      }
    };
    Pose2D prev(1,1,0);
    for (size_t i=0;i<route.size();++i) {
      ASSERT_TRUE(g.sweptClear(prev,route[i]));
      if (legs[i]==CleaningLeg::Transit) transit+=route[i].distanceTo(prev);
      const double len=prev.distanceTo(route[i]);
      distance+=len;
      const double da=std::remainder(route[i].theta-prev.theta,2*M_PI);
      const int count=1+int((len+std::fabs(da*c.tool_offset_y))/.01);
      for (int k=1;k<=count;++k) {
        const double t=double(k)/count;
        stamp(prev.x+t*(route[i].x-prev.x),prev.y+t*(route[i].y-prev.y),prev.theta+t*da);
      }
      g.updateCovered(route[i]);
      prev=route[i];
    }
    const auto repeated=std::count_if(passes.begin(),passes.end(),[](int n){return n>1;});
    std::cout<<"mode="<<mode<<" transit="<<transit<<" coverage="<<g.stats().coverageRate()
             <<" distance="<<distance<<" repeated_m2="<<.0025*repeated
             <<" search_ms="<<r.elapsed_ms<<" groups="<<r.partitions<<"\n";
  }
}

TEST(JointOrder, PartitionedFloorWithIsland)
{
  CoverageConfig c;
  c.joint_order=true; c.order_budget_ms=1000.;
  auto g=grid(c);
  std::vector<int8_t> cells(8000,0);
  for (int y=30;y<50;++y) for (int x=40;x<60;++x) cells[y*100+x]=100;
  g.updateStaticObstacles(cells);
  std::vector<Pose2D> route;
  OrderReport report;
  Pose2D last(.5,.5,0);
  ASSERT_TRUE(g.buildRoute(last,route,nullptr,&report));
  EXPECT_GT(report.partitions,1u);
  EXPECT_TRUE(report.selected) << report.partitions << " " << report.elapsed_ms;
  for (const auto & p : route) {
    ASSERT_TRUE(g.sweptClear(last,p));
    last=p;
  }
  std::cout<<"partitioned groups="<<report.partitions<<" cost="<<report.cost
           <<" search_ms="<<report.elapsed_ms<<"\n";
}


TEST(Boundary, MirrorAndRejectBlindTurns)
{
  EdgeCleaningConfig c;
  c.body={{-.25,.33},{.64,.33},{.64,-.33},{-.25,-.33}};
  c.min_clearance=.03; c.tool_radius=.4;
  for (int s : {-1,1}) {
    EdgeCleaningState state;
    std::vector<std::pair<double,double>> pts;
    auto run=[&](){return followBoundary({},s,pts,1.,c,state);};
    for (int i=-10;i<=25;++i) if (i<3 || i>16) pts.emplace_back(.05*i,s*.50);
    auto door=run();
    EXPECT_EQ(door.reason,"doorway");
    EXPECT_LE(door.command.linear_x,.14);
    pts.clear();
    for (int i=-10;i<=18;++i) pts.emplace_back(.05*i,s*.5);
    for (int i=1;i<=9;++i) pts.emplace_back(.90,s*(.5-.05*i));
    auto turn=run();
    EXPECT_EQ(turn.reason,"inner_corner");
    EXPECT_LT(s*turn.command.angular_z,0);
    pts.clear();
    for (int i=-10;i<=2;++i) pts.emplace_back(.05*i,s*.5);
    EXPECT_FALSE(run().tracking);
    for (int i=1;i<=9;++i) pts.emplace_back(.10,s*(.5+.05*i));
    turn=run();
    EXPECT_EQ(turn.reason,"outer_corner");
    EXPECT_GT(s*turn.command.angular_z,0);
    pts.clear();
    for (int i=-10;i<=30;++i) pts.emplace_back(.05*i,s*.55);
    for (int i=0;i<6;++i) pts.emplace_back(.81,s*(.1+.02*i));
    EXPECT_EQ(run().reason,"island");
    pts.emplace_back(.4,s*.2);
    EXPECT_FALSE(run().tracking);
    pts.clear();
    EXPECT_FALSE(run().tracking);
    EXPECT_EQ(run().command.linear_x,0.);
  }
}

TEST(Boundary, CrossDoorAndReacquireWithFreshScans)
{
  EdgeCleaningConfig c;
  c.body={{-.25,.33},{.64,.33},{.64,-.33},{-.25,-.33}};
  c.min_clearance=.03;
  c.tool_radius=.4;
  for (int side : {-1,1}) {
    EdgeCleaningState state;
    bool crossed=false;
    for (int i=0;i<=60;++i) {
      const double x=.05*i;
      std::vector<std::pair<double,double>> pts;
      for (int j=-30;j<=30;++j)
        if (i+j<=10 || i+j>=26) pts.emplace_back(.05*j,side*.45);
      const auto cmd=followBoundary({x,0,0},side,pts,.1*i,c,state);
      ASSERT_TRUE(cmd.tracking) << x << " " << cmd.reason;
      if (x>=.5 && x<=1.3) {
        ASSERT_EQ(cmd.reason,"doorway");
        crossed=true;
      }
      EXPECT_NEAR(cmd.command.angular_z,0.,1e-5);
      EXPECT_NEAR(cmd.gap,.05,1e-5);
    }
    EXPECT_TRUE(crossed);
    EXPECT_EQ(state.reason,"tracking");
  }
  // A partial return ahead of the robot cannot prove a doorway is bounded.
  EdgeCleaningState state;
  std::vector<std::pair<double,double>> points;
  for (int j=-20;j<=2;++j) points.emplace_back(.05*j,.45);
  points.emplace_back(.9,.45);
  EXPECT_FALSE(followBoundary({},1,points,1.,c,state).tracking);
}

TEST(Adaptive, SlipLoadDropoutAndRecovery)
{
  for (int source : {0,1,2}) {
    CleaningMotion m;
    for (int i=0;i<8;++i) {
      if (source==0) m.observe(i*.1,.9,.1,0,.25,0);
      if (source==1) m.observe(i*.1,.5,.01,0,.15,0);
      if (source==2) m.observe(i*.1,0,0,12,0,5);
    }
    AdaptiveLimits active;
    active.include(m,.72);
    EXPECT_EQ(active.confidence,1.);
    EXPECT_LT(active.speed,.6);
    EXPECT_LT(active.turn,active.speed);
    EXPECT_LT(active.ramp(.4,0,.5,.1),.05);
    EXPECT_EQ(active.ramp(0,.3,.5,.1),0.);
    AdaptiveLimits missing;
    missing.include(m,2.);
    EXPECT_EQ(missing.confidence,0.);
    EXPECT_LE(missing.speed,active.speed);
    for (int i=0;i<100;++i) m.observe(2+i*.1,0,0,0,1,1);
    AdaptiveLimits normal;
    normal.include(m,11.95);
    EXPECT_GT(normal.speed,.99);
  }
}

TEST(Inspection, RejectUnknownAndGlare)
{
  std::vector<uint8_t> labels{3,3,1,1,3,3,1,2,0,0,2,2,0,0,2,2};
  auto result=sampleFloorLabels(labels,4,4,4,2);
  ASSERT_EQ(result.size(),2u);
  EXPECT_EQ(result[0].code,0);
  EXPECT_EQ(result[1].code,2);
  EXPECT_TRUE(sampleFloorLabels(labels,4,5,4,2).empty());
  EXPECT_TRUE(sampleFloorLabels({0,0,0,0},2,2,2,2).empty());
  EXPECT_EQ(sampleFloorLabels({1,1,1,0},2,2,2,2).at(0).code,1);
}

TEST(Inspection, TwoIndependentFramesAfterRealPass)
{
  CoverageConfig c;
  c.quality_feedback=c.resweep_dirt=c.post_pass_inspection=true;
  c.retry_limit=1;
  auto g=grid(c);
  Pose2D p(1.,1.,0);
  ToolFeedback f{true,true,false,false};
  f.stamp=1.;
  g.updateTools(p,f);
  EXPECT_GT(g.cleaningStats().unresolved,0u);
  EXPECT_TRUE(g.observeDefect(p,false,1.1));
  EXPECT_FALSE(g.confirmClean(p,1.2));
  f.stamp=2.;
  g.updateTools(p,f);
  EXPECT_FALSE(g.confirmClean(p,1.7));
  EXPECT_FALSE(g.confirmClean(p,2.1));
  EXPECT_FALSE(g.confirmClean(p,2.1));
  EXPECT_TRUE(g.confirmClean(p,2.2));
  EXPECT_EQ(g.cleaningStats().verified,1u);
  EXPECT_FALSE(g.observeDefect(p,true,2.3));
  EXPECT_FALSE(g.observeDefect(p,false,2.5));
  EXPECT_FALSE(g.confirmClean(p,2.6));
  EXPECT_FALSE(g.confirmClean(p,2.8));
  EXPECT_EQ(g.stats().retry_uncovered,0u);
  EXPECT_EQ(g.cleaningStats().wet_alerts,1u);
  EXPECT_EQ(g.cleaningStats().verified,0u);
}

TEST(Inspection, BudgetExhaustedRequiresNewBrushPass)
{
  CoverageConfig c;
  c.quality_feedback=c.resweep_dirt=c.post_pass_inspection=true;
  c.retry_limit=0;
  auto g=grid(c);
  ToolFeedback f{true,true,false,false};
  const Pose2D p(1,1,0);
  f.stamp=1.;
  g.updateTools(p,f);
  ASSERT_FALSE(g.observeDefect(p,false,2.));
  f.stamp=1.9;
  g.updateTools(p,f);
  f.stamp=2.05;
  f.feedback_stamp=1.95;
  g.updateTools(p,f);
  EXPECT_FALSE(g.confirmClean(p,2.1));
  EXPECT_FALSE(g.confirmClean(p,2.2));
  EXPECT_EQ(g.cleaningStats().unresolved,g.stats().covered);
  EXPECT_EQ(g.stats().retry_uncovered,0u);
  f.stamp=3.;
  f.feedback_stamp=3.;
  g.updateTools(p,f);
  EXPECT_FALSE(g.confirmClean(p,3.1));
  EXPECT_TRUE(g.confirmClean(p,3.2));
}
}  // namespace
