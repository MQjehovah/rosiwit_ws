#include <gtest/gtest.h>
#include "rosiwit_navigation/nav_core/confined_navigation.hpp"
#include "rosiwit_navigation/nav_core/edge_transitions.hpp"

namespace {
using namespace rosiwit_navigation::core;
const FootprintBounds body{-.262,.644,-.338,.338};

BodyScan aisle(double y, double h, double width=.86)
{
  BodyScan scan;
  for (double x=-.28;x<1.37;x+=.04)
    for (int side : {-1,1})
      scan.emplace_back(x,(side*width/2-y-x*std::sin(h))/std::cos(h));
  return scan;
}

TEST(Confined, MirrorsAndCentersWithHeadingError)
{
  for (int sign : {-1,1}) {
    double y=.045*sign, h=.015*sign;
    for (int i=0;i<160;i++) {
      VelocityCommand cmd(.4,0,0);
      ASSERT_TRUE(guideNarrowPassage(aisle(y,h),body,.18,cmd));
      EXPECT_LE(cmd.linear_x,.18);
      if (!i) EXPECT_LT(sign*cmd.angular_z,0);
      h+=.1*cmd.angular_z;
      y+=.1*cmd.linear_x*std::sin(h);
      EXPECT_LT(std::fabs(y)+.644*std::fabs(std::sin(h)),.43-.338-.02);
    }
    EXPECT_NEAR(y,0,.005);
    EXPECT_NEAR(h,0,.005);
  }
}

TEST(Confined, NeverTakesOverStopsTurnsOrDetours)
{
  for (auto cmd : {VelocityCommand{},VelocityCommand(-.3,0,0),VelocityCommand(.2,0,.45)}) {
    const auto prev=cmd;
    EXPECT_FALSE(guideNarrowPassage(aisle(0,0),body,.18,cmd));
    EXPECT_DOUBLE_EQ(cmd.linear_x,prev.linear_x);
    EXPECT_DOUBLE_EQ(cmd.angular_z,prev.angular_z);
  }
  VelocityCommand cmd(.4,0,.01);
  EXPECT_FALSE(guideNarrowPassage(aisle(0,0,1.6),body,.18,cmd));
  EXPECT_FALSE(guideNarrowPassage(aisle(0,0,.69),body,.18,cmd));
  auto scan=aisle(0,0);
  scan.emplace_back(.84,0);
  EXPECT_FALSE(guideNarrowPassage(scan,body,.18,cmd));
  scan=aisle(0,0);
  scan.erase(std::remove_if(scan.begin(),scan.end(),[](auto p){
    return p.second<0 && p.first>.1 && p.first<.93;
  }),scan.end());
  EXPECT_FALSE(guideNarrowPassage(scan,body,.18,cmd));
  EXPECT_DOUBLE_EQ(cmd.linear_x,.4);
}

Costmap openMap()
{
  Costmap m{};
  m.width=m.height=120;
  m.origin_x=m.origin_y=-3;
  m.resolution=.05;
  m.data.resize(m.width*m.height);
  return m;
}

TEST(Confined, RetreatStopsOnNewReturnsOrMissingRearSector)
{
  BodyScan free{{-2,0},{-2,.4},{-2,-.4}};
  ASSERT_TRUE(rearObserved(free,.8,body));
  auto intruder=free;
  intruder.emplace_back(-.61,.2);
  EXPECT_FALSE(rearObserved(intruder,.8,body));
  free.pop_back();
  EXPECT_FALSE(rearObserved(free,.8,body));
}

TEST(Confined, TurnOnlyInVerifiedPocket)
{
  auto map=openMap();
  BodyScan scan{{-2,0},{-2,.4},{-2,-.4},{1.,0}};
  EXPECT_EQ(findTurnPocket(map,scan,{},body,.78,1.2),0.);
  // Side walls end at x=-.3. A spin here or after 60 cm would hit the corner.
  for(int j : {50,69}) for(int i=54;i<90;++i) map.data[j*120+i]=100;
  EXPECT_LT(findTurnPocket(map,scan,{},body,.78,.6),0.);
  double d=findTurnPocket(map,scan,{},body,.78,1.2);
  ASSERT_GE(d,.9);
  EXPECT_LE(d,1.2);
  scan.push_back({-.65,-.3});
  EXPECT_LT(findTurnPocket(map,scan,{},body,.78,1.2),0.);
  scan.pop_back();
  scan.pop_back();
  scan.pop_back();
  EXPECT_LT(findTurnPocket(map,scan,{},body,.78,1.2),0.);
}

TEST(Confined, RejectUnknownBoundaryAndNewObstacle)
{
  auto map=openMap();
  map.data[60*120+75]=-1;
  EXPECT_FALSE(turnDiskClear(map,{},.78));
  EXPECT_FALSE(turnDiskClear(map,{-2.6,0,0},.78));
  EXPECT_FALSE(turnScanClear({{.6,-.4}},0,.78));
  EXPECT_FALSE(turnScanClear({},0,.78));
  EXPECT_FALSE(rearObserved({{-2.,.2},{-2.,.35},{-2.,.4}},.9,body));
}

TEST(Confined, TransientClearDoesNotResetFailureDeadline)
{
  BlockedProgress b;
  b.begin({},10);
  EXPECT_FALSE(b.expired({},20,30));
  b.begin({},30);
  EXPECT_TRUE(b.expired({.02,0,1.5},40,30));
  EXPECT_FALSE(b.expired({.4,0,0},41,30));
  b.begin({.4,0,0},42);
  EXPECT_FALSE(b.expired({.4,0,0},45,30));
  EXPECT_FALSE(b.expired({.4,0,0},100,0));
}

TEST(Confined, EdgeTargetNeverClosesInsideSweepPadding)
{
  EdgeCleaningConfig cfg;
  cfg.body={{-.262,-.338},{.644,-.338},{.644,.338},{-.262,.338}};
  cfg.tool_radius=.25;
  cfg.min_clearance=.04;
  cfg.predictive=true;
  for (int side : {-1,1}) {
    BodyScan pts;
    for (int i=-10;i<=28;++i) pts.emplace_back(i*.05,side*.408);
    EdgeCleaningState state;
    auto c=followBoundary({},side,pts,1.,cfg,state);
    ASSERT_TRUE(c.tracking) << c.reason;
    EXPECT_GT(c.command.linear_x,0.);
    EXPECT_NEAR(c.command.angular_z,0.,.001);
    pts.emplace_back(.72,0.);
    EXPECT_FALSE(followBoundary({},side,pts,1.1,cfg,state).tracking);
  }
}
}

#ifdef ROSIWIT_TEST_OWN_MAIN
int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
#endif
