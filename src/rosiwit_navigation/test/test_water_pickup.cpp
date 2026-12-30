#include <gtest/gtest.h>
#include "../plugins/water_pickup.hpp"

namespace {
using namespace rosiwit_navigation;
using cleaning::WaterPickup;
using cleaning::PickupGeometry;
using core::Pose2D;

PickupGeometry setup(bool hinged=false) {
  PickupGeometry g;
  g.brush_width=.50; g.brush_x=.30;
  g.bar_width=.81; g.bar_x=-.30;
  if (hinged) { g.arm=.25; g.swing_limit=.52; }
  return g;
}
core::Path line(double length) {
  core::Path p;
  p.points.emplace_back(Pose2D(0,0,0));
  p.points.emplace_back(Pose2D(length,0,0));
  return p;
}

TEST(WaterPickup, RejectInvalidGeometryAndNonCollectiblePlans) {
  auto g=setup();
  g.bar_width=.49;
  EXPECT_FALSE(WaterPickup(g).valid());
  g=setup(); g.bar_y=.19;
  EXPECT_FALSE(WaterPickup(g).valid());
  g=setup(); g.bar_x=.25;
  EXPECT_FALSE(WaterPickup(g).valid());
  WaterPickup w(setup());
  EXPECT_TRUE(w.valid());
  EXPECT_FALSE(w.plan(line(.75),{},.10));
  w.reset();
  EXPECT_FALSE(w.plan(line(-3),{},.10));
}

TEST(WaterPickup, StraightAndDrainingUseMeasuredHistory) {
  for (bool hinged : {false,true}) {
    WaterPickup w(setup(hinged));
    ASSERT_TRUE(w.valid());
    ASSERT_TRUE(w.plan(line(3),{},.15));
    EXPECT_NEAR(w.leadDistance(),.85,.03);
    for (int i=0;i<=35;++i) {
      ASSERT_TRUE(w.observe({{i*.04,0,0},i*.1,0,true,true}));
      EXPECT_TRUE(w.primaryAllowed());
      EXPECT_TRUE(w.accepts({.15,0,0}));
    }
    EXPECT_GT(w.pending(),0u);
    EXPECT_FALSE(w.accepts({0,0,.2}));
    EXPECT_FALSE(w.accepts({-.1,0,0}));
    EXPECT_FALSE(w.accepts({.1,0,1.}));
    EXPECT_TRUE(w.accepts({}));
    ASSERT_TRUE(w.plan(line(4),{},.1));
    EXPECT_GT(w.pending(),0u);
    ASSERT_TRUE(w.observe({{1.4,0,0},3.6,0,false,true}));
    auto options=w.runouts();
    ASSERT_FALSE(options.empty());
    EXPECT_GT(options.front().points.back().pose.x-1.4,.85);
    double t=3.6;
    for (auto & pt:options.front().points) {
      t+=.1;
      ASSERT_TRUE(w.observe({pt.pose,t,0,false,true})) << w.reason();
    }
    EXPECT_EQ(w.pending(),0u);
    EXPECT_TRUE(w.accepts({0,0,.2}));
  }
}

TEST(WaterPickup, LaterPivotCannotCertifyEarlierSweep) {
  WaterPickup w(setup());
  auto p=line(2.0);
  p.points.emplace_back(Pose2D(2.,0.,M_PI/2));
  p.points.emplace_back(Pose2D(2.,2.,M_PI/2));
  ASSERT_TRUE(w.plan(p,{},.15));
  for(int i=0;i<=18;++i) {
    ASSERT_TRUE(w.observe({{i*.1,0,0},i*.2,0,false,true}));
    if (i==4) EXPECT_TRUE(w.primaryAllowed());
    if (i==15) EXPECT_FALSE(w.primaryAllowed());
  }
}

TEST(WaterPickup, NeverCertifyMissingOrMissedCollection) {
  for (bool miss:{false,true}) {
    WaterPickup w(setup());
    ASSERT_TRUE(w.plan(line(3),{},.1));
    ASSERT_TRUE(w.observe({{},.1,0,true,true}));
    bool ok=true;
    for(int i=1;i<30 && ok;++i) {
      ok=w.observe({{i*.04,miss?.34:0.,0},.1+i*.1,0,false,miss});
    }
    EXPECT_FALSE(ok);
    EXPECT_GT(w.pending(),0u);
    EXPECT_FALSE(w.accepts({.1,0,0}));
  }
}

TEST(WaterPickup, JointTracksTurningAndValidatesFeedback) {
  auto g=setup(true);
  WaterPickup w(g);
  ASSERT_TRUE(w.plan(line(4),{},.1));
  ASSERT_TRUE(w.observe({{},.1,0,false,true}));
  ASSERT_TRUE(w.observe({{.05,.002,.08},.2,0,false,true}));
  EXPECT_LT(w.jointAngle(),-.04);
  g.measured_joint=true;
  WaterPickup measured(g);
  EXPECT_FALSE(measured.observe({{},.1,.9,true,true}));
}
}

TEST(WaterPickup, EqualRadiusAtLowerSpeedCannotCureMissedStrip) {
  for (bool hinged:{false,true}) {
    WaterPickup w(setup(hinged));
    ASSERT_TRUE(w.plan(line(3),{},.15));
    ASSERT_TRUE(w.observe({{},1.,0.,true,true}));
    const double limit=w.curvatureLimit();
    ASSERT_GT(limit,.25);
    EXPECT_TRUE(w.accepts({.2,0,.2*.5*limit}));
    EXPECT_TRUE(w.accepts({.2,0,-.2*.5*limit}));
    EXPECT_FALSE(w.accepts({.2,0,.2*(limit+.1)}));
    EXPECT_FALSE(w.accepts({.05,0,.05*(limit+.1)}));
  }
}

TEST(WaterPickup, ARealTurnCanDrainFromEitherSide) {
  for (bool hinged:{false,true}) for (int side:{-1,1}) {
    WaterPickup w(setup(hinged));
    auto point=[&](double d) {
      return Pose2D(2*std::sin(.5*d),side*2*(1-std::cos(.5*d)),side*.5*d);
    };
    core::Path route;
    for(int i=0;i<=90;i++) route.points.emplace_back(point(i*.04));
    ASSERT_TRUE(w.plan(route,{},.15));
    for (int i=0;i<=30;++i) {
      ASSERT_TRUE(w.observe({point(i*.04),i*.1,0.,true,true})) << w.reason();
      ASSERT_TRUE(w.primaryAllowed());
      EXPECT_TRUE(w.accepts({.2,0,.1*side}));
    }
    ASSERT_TRUE(w.observe({point(1.2),3.1,0.,false,true}));
    auto paths=w.runouts();
    ASSERT_FALSE(paths.empty());
    double t=3.1;
    for (const auto & p:paths.front().points) {
      t+=.1;
      ASSERT_TRUE(w.observe({p.pose,t,0.,false,true})) << w.reason();
    }
    EXPECT_EQ(w.pending(),0u);
  }
}

TEST(WaterPickup, ToolEnvelopeIncludesSwingAndBothEndpoints) {
  auto g=setup(true);
  WaterPickup w(g);
  const auto box=w.envelope();
  ASSERT_GE(box.size(),4u);
  for (int j=-20;j<=20;++j) {
    const double phi=j*g.swing_limit/20;
    for (int side:{1,-1}) {
      const double x=g.bar_x+g.arm*(1-std::cos(phi))-side*.5*g.bar_width*std::sin(phi);
      const double y=g.bar_y-g.arm*std::sin(phi)+side*.5*g.bar_width*std::cos(phi);
      EXPECT_GE(x,box[2].first-1e-9);
      EXPECT_LE(x,box[3].first+1e-9);
      EXPECT_GE(y,box[2].second-1e-9);
      EXPECT_LE(y,box[3].second+1e-9);
    }
  }
}

TEST(WaterPickup, TeleportCannotEraseMeasuredPendingArea) {
  WaterPickup w(setup());
  ASSERT_TRUE(w.plan(line(4),{},.15));
  ASSERT_TRUE(w.observe({{},1.,0.,true,true}));
  EXPECT_FALSE(w.observe({{2.,0.,0.},2.,0.,false,true}));
  EXPECT_GT(w.pending(),0u);
  EXPECT_FALSE(w.accepts({.1,0,0}));
}

TEST(WaterPickup, AlignBeforeStartingAndPreserveWetHistoryOnReplan) {
  WaterPickup w(setup(true));
  ASSERT_TRUE(w.plan(line(3.),{},.15));
  ASSERT_TRUE(w.observe({{0,0,.45},.1,0,false,true}));
  EXPECT_FALSE(w.primaryAllowed());
  ASSERT_TRUE(w.observe({{},.4,0,false,true}));
  ASSERT_TRUE(w.primaryAllowed());
  ASSERT_TRUE(w.observe({{},.5,0,true,true}));
  ASSERT_TRUE(w.observe({{.04,0,0},.6,0,false,true}));
  const auto pending=w.pending();
  ASSERT_GT(pending,0u);
  ASSERT_TRUE(w.plan(line(4.),{},.15));
  EXPECT_EQ(pending,w.pending());
  EXPECT_FALSE(w.accepts({-.1,0,0}));
  EXPECT_FALSE(w.accepts({0,0,.1}));
  EXPECT_TRUE(w.accepts({0,0,0}));
}
