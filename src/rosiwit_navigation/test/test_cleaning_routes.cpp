#include <gtest/gtest.h>
#include "rosiwit_navigation/nav_core/coverage_grid.hpp"
#include "../plugins/water_pickup.hpp"

namespace {
using namespace rosiwit_navigation;
using namespace core;

struct Room {
  CoverageConfig cfg;
  CoverageGrid grid;
  CostmapGridInfo info;
  std::vector<int8_t> map;
  std::vector<Pose2D> polygon;
  Pose2D start{1.5,1.5,0.};
  Room(double w=8,double h=4) {
    info.width=240;
    info.height=180;
    info.resolution=.05;
    map.resize(info.width*info.height);
    polygon={{1,1,0},{1+w,1,0},{1+w,1+h,0},{1,1+h,0}};
    cfg.cleaning_routes=true;
    cfg.route_budget_ms=2000;
    cfg.tool_width=.5;
  }
  bool init() {
    if (!grid.initialize(info,polygon,cfg)) return false;
    grid.updateStaticObstacles(map);
    return true;
  }
  std::vector<Pose2D> path;
  std::vector<CleaningLeg> legs;
  OrderReport report;
  bool plan(const WorkPreview & preview={}) {
    return grid.buildRoute(start,path,&legs,&report,preview);
  }
  void verify() {
    ASSERT_EQ(path.size(),legs.size());
    auto last=start;
    for (const auto & p:path) {
      ASSERT_TRUE(grid.sweptClear(last,p));
      last=p;
    }
  }
};

TEST(CleaningRoutes, ScoreIsSeparateFromMeasuredProgress) {
  Room r;
  ASSERT_TRUE(r.init());
  const auto before=r.grid.encode();
  ASSERT_TRUE(r.plan());
  r.verify();
  EXPECT_EQ(before,r.grid.encode());
  EXPECT_GE(r.report.candidates,4);
  EXPECT_GT(r.report.cleaning.new_area,28.);
  EXPECT_LE(r.report.cleaning.new_area,32.01);
  EXPECT_GT(r.report.cleaning.pivots,0u);
  EXPECT_LT(r.report.cleaning.pivots,24u);
  EXPECT_GT(r.report.cleaning.starts,0u);
  EXPECT_GT(r.report.cleaning.transit_m,0);
  EXPECT_GT(r.report.cleaning.seconds,1.);
  std::cout<<"room variant="<<r.report.variant<<" area="<<r.report.cleaning.new_area
    <<" pivots="<<r.report.cleaning.pivots<<" seconds="<<r.report.cleaning.seconds
    <<" ms="<<r.report.planning_ms<<std::endl;
}

TEST(CleaningRoutes, PreviewCanVetoPreferredDirectionOrAllWork) {
  Room r;
  ASSERT_TRUE(r.init());
  // The tool can only run while travelling vertically.
  ASSERT_TRUE(r.plan([](const Path & path,std::vector<bool> & mask,double) {
    for (size_t i=0;i<path.size();++i)
      mask[i]=i+1<path.size() && mask[i+1] && std::fabs(std::sin(path.points[i+1].pose.theta))>.99;
    return true;
  }));
  EXPECT_EQ(r.report.variant&1,1);
  EXPECT_GT(r.report.cleaning.new_area,25.);
  EXPECT_FALSE(r.plan([](const Path &,std::vector<bool> &,double) {return false;}));
  EXPECT_TRUE(r.path.empty());
  EXPECT_TRUE(r.legs.empty());
}

TEST(CleaningRoutes, BoundedSearchKeepsFeasibleBaselineAndAvoidsObstacles) {
  Room r;
  r.cfg.route_budget_ms=0;
  for(int y=49;y<69;++y) for(int x=88;x<109;++x) r.map[y*r.info.width+x]=100;
  ASSERT_TRUE(r.init());
  ASSERT_TRUE(r.plan());
  r.verify();
  const auto original=r.report.cleaning;
  EXPECT_TRUE(r.report.budget_reached);
  EXPECT_EQ(r.report.variant,0);
  r.cfg.route_budget_ms=2000;
  ASSERT_TRUE(r.init());
  ASSERT_TRUE(r.plan());
  r.verify();
  EXPECT_GE(r.report.cleaning.new_area,original.new_area);
  std::cout<<"island variant="<<r.report.variant<<" area="<<original.new_area<<" -> "
    <<r.report.cleaning.new_area<<" pivots="<<original.pivots<<" -> "<<r.report.cleaning.pivots<<std::endl;
}

TEST(CleaningRoutes, HeadlandImprovesPickupWithoutMutatingLivePlugin) {
  Room r(8,6);
  r.cfg.tool_offset_x=.30;
  r.cfg.recovery_x=-.30;
  r.cfg.recovery_width=.81;
  r.cfg.headland_width=1.;
  r.cfg.front=.55; r.cfg.rear=.3; r.cfg.half_width=.405;
  ProcessGeometry g;
  g.bar_width=.81;g.bar_x=-.3;g.brush_width=.5;g.brush_x=.3;
  cleaning::WaterPickup pickup(g);
  ASSERT_TRUE(pickup.observe({r.start,.1,0,true,true}));
  const auto count=pickup.pending();
  ASSERT_GT(count,0u);
  const auto snapshot=pickup.workPreview();
  r.cfg.route_budget_ms=0;
  ASSERT_TRUE(r.init());
  ASSERT_TRUE(r.plan(snapshot));
  const auto original=r.report.cleaning;
  r.cfg.route_budget_ms=2000;
  ASSERT_TRUE(r.init());
  ASSERT_TRUE(r.plan(snapshot));
  r.verify();
  EXPECT_EQ(count,pickup.pending());
  EXPECT_GT(r.report.cleaning.new_area,original.new_area);
  EXPECT_TRUE(r.report.variant&4);
  std::cout<<"pickup variant="<<r.report.variant<<" area="<<original.new_area<<" -> "
    <<r.report.cleaning.new_area<<" ms="<<r.report.planning_ms<<std::endl;
}
TEST(CleaningRoutes, CoveredCenterlineDoesNotHideUnwashedStrip) {
  Room r(6,3);
  r.cfg.route_budget_ms=0;
  ASSERT_TRUE(r.init());
  ASSERT_TRUE(r.plan());
  // Run the centerlines with a small inward tracking error on the first
  // row. All centers have been brushed but the outside margin still needs work.
  for (size_t i=0;i<r.path.size();++i) {
    auto p=r.path[i];
    if (r.legs[i]!=CleaningLeg::Sweep) { r.grid.breakSweep(); continue; }
    if (p.y<1.3) p.y+=.15;
    r.grid.updateCovered(p);
  }
  const auto before=r.grid.stats();
  ASSERT_GT(before.uncovered,0u);
  ASSERT_TRUE(r.plan());
  EXPECT_GT(r.report.cleaning.new_area,.15);
  EXPECT_LE(r.report.cleaning.new_area,before.uncovered*.0025+1e-5);
  EXPECT_EQ(before.uncovered,r.grid.stats().uncovered);
}

TEST(CleaningRoutes, InvalidConfigurationAndMalformedForecastFailClosed) {
  Room r;
  r.cfg.planning_speed=0;
  EXPECT_FALSE(r.init());
  r.cfg.planning_speed=.4;
  ASSERT_TRUE(r.init());
  EXPECT_FALSE(r.plan([](const Path &,std::vector<bool> & mask,double) {
    mask.clear();
    return true;
  }));
  EXPECT_TRUE(r.path.empty());
  EXPECT_TRUE(r.legs.empty());
}
TEST(CleaningRoutes, FullRowChangeDrainsBeforePivotAndRestarts) {
  for (bool hinged:{false,true}) {
    Room r(5,2);
    r.start={1.8,1.5,0.};
    r.cfg.tool_offset_x=.30;
    r.cfg.recovery_x=-.30;
    r.cfg.recovery_width=.81;
    ProcessGeometry g;
    g.bar_width=.81; g.bar_x=-.3; g.brush_width=.5; g.brush_x=.3;
    if (hinged) {g.arm=.25; g.swing_limit=.52;}
    cleaning::WaterPickup pickup(g);
    ASSERT_TRUE(r.init());
    const auto preview=pickup.workPreview();
    ASSERT_TRUE(r.plan(preview));
    Path path;
    std::vector<bool> work{false};
    path.points.emplace_back(r.start);
    for (size_t i=0;i<r.path.size();++i) {
      PathPoint p(r.path[i]);
      p.velocity_x=p.pose.distanceTo(path.points.back().pose)>.001 ? 1. : 0.;
      path.points.push_back(p);
      work.push_back(r.legs[i]==CleaningLeg::Sweep || r.legs[i]==CleaningLeg::Edge);
    }
    ASSERT_TRUE(pickup.plan(path,work,.15));
    ASSERT_TRUE(preview(path,work,.15));
    double stamp=0;
    size_t starts=0;
    bool previous=false;
    ASSERT_TRUE(pickup.observe({r.start,stamp,0,false,true}));
    // Ideal tracking with acknowledgements and a dry turn at each row end.
    for (size_t i=1;i<path.size();++i) {
      const auto & a=path.points[i-1].pose;
      const auto & b=path.points[i].pose;
      const auto yaw=std::remainder(b.theta-a.theta,2*M_PI);
      const bool pivot=a.distanceTo(b)<.001;
      const bool active=!pivot && work[i-1];
      if (pivot) ASSERT_EQ(pickup.pending(),0u) << "pivot at " << i;
      if (active && !previous) ++starts;
      previous=active;
      const int n=1+int(std::ceil(std::fabs(yaw)/.04+a.distanceTo(b)/.02));
      for (int j=1;j<=n;++j) {
        const double u=double(j)/n;
        Pose2D p{a.x+(b.x-a.x)*u,a.y+(b.y-a.y)*u,a.theta+yaw*u};
        stamp+=.05;
        ASSERT_TRUE(pickup.observe({p,stamp,0,active,true})) << pickup.reason();
      }
    }
    EXPECT_EQ(pickup.pending(),0u);
    EXPECT_GE(starts,3u);
  }
}
} // namespace
