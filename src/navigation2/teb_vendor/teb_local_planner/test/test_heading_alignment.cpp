#include <gtest/gtest.h>
#include <vector>
#include "teb_local_planner/heading_alignment.h"

using namespace teb_local_planner::heading_alignment;

TEST(HeadingAlignment, HysteresisAndDirectionAcrossPi)
{
  State state;
  const double enter = pi/2., exit = pi/9.;
  EXPECT_EQ(state.update(pi/3.,0.,enter,exit),0.);
  EXPECT_FALSE(state.active());
  EXPECT_GT(state.update(pi-.01,0.,enter,exit),0.);
  EXPECT_TRUE(state.active());
  EXPECT_GT(state.update(-pi+.01,0.,enter,exit),0.);
  EXPECT_GT(state.update(pi-.01,pi/2.,enter,exit),0.);
  EXPECT_EQ(state.update(pi-.01,pi-.15,enter,exit),0.);
  EXPECT_FALSE(state.active());
  EXPECT_LT(state.update(-2.,0.,enter,exit),0.);
  state.reset();
  EXPECT_FALSE(state.active());
}

TEST(HeadingAlignment, RerouteReleasesOldDirection)
{
  State state;
  EXPECT_GT(state.update(2.,0.,pi/2.,pi/9.),0.);
  EXPECT_EQ(state.update(-.4,0.,pi/2.,pi/9.),0.);
  EXPECT_FALSE(state.active());
}

TEST(HeadingAlignment, SamplesLocalGuideRatherThanGoal)
{
  struct Point {double x,y;};
  const std::vector<Point> points{{0.,0.},{-.3,0.},{-.9,0.},{0.,3.}};
  double heading = 0.;
  const auto get = [&](std::size_t i) {return points[i];};
  ASSERT_TRUE(pathHeading(points.size(),get,0.,0.,.6,heading));
  EXPECT_NEAR(std::abs(heading),pi,1e-12);
  EXPECT_FALSE(pathHeading(1,get,0.,0.,.6,heading));
}

TEST(HeadingAlignment, CommandRampAndLimit)
{
  double w=0.;
  for (int i=0;i<100;++i) {
    const double next=angularCommand(pi,w,.4,.2,.05);
    EXPECT_LE(next,.4+1e-12);
    EXPECT_LE(next-w,.01+1e-12);
    w=next;
  }
  EXPECT_NEAR(w,.4,1e-12);
  EXPECT_LT(angularCommand(-1.,0.,.4,.2,.05),0.);
  EXPECT_EQ(angularCommand(0.,w,.4,.2,.05),0.);
  EXPECT_EQ(angularCommand(1.,w,0.,.2,.05),0.);
}
