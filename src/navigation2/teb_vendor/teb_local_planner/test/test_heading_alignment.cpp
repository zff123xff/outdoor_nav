#include <gtest/gtest.h>
#include <vector>
#include "teb_local_planner/heading_alignment.h"
#include "teb_local_planner/path_progress.h"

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

TEST(PathProgress, SegmentProjectionAndMonotonicFraction)
{
  struct Point {double x,y;};
  const std::vector<Point> p{{0.,0.},{2.,0.},{4.,0.}};
  auto get = [&](std::size_t i) {return p[i];};
  using teb_local_planner::path_progress::nearest;
  auto m = nearest(p.size(), get, 1.5, .2, 0., 10.);
  ASSERT_TRUE(m);
  EXPECT_EQ(m->index, 0u);
  EXPECT_NEAR(m->fraction, .75, 1e-12);
  EXPECT_NEAR(m->distance, .2, 1e-12);
  m = nearest(p.size(), get, 1., 0., .75, 1.);
  ASSERT_TRUE(m);
  EXPECT_NEAR(m->fraction, .75, 1e-12);
  m = nearest(p.size(), get, 4., 0., .75, 1.);
  ASSERT_TRUE(m);
  EXPECT_EQ(m->index, 1u);
  EXPECT_NEAR(m->fraction, .25, 1e-12);
}

TEST(PathProgress, NearbyReturnBranchDoesNotJumpDuringTracking)
{
  struct Point {double x,y;};
  const std::vector<Point> p{{0.,0.},{3.,0.},{3.,.1},{0.,.1}};
  auto get = [&](std::size_t i) {return p[i];};
  using teb_local_planner::path_progress::nearest;
  auto m = nearest(p.size(), get, .5, .09, 0., 1.);
  ASSERT_TRUE(m);
  EXPECT_EQ(m->index, 0u);
  EXPECT_NEAR(m->fraction, .5/3., 1e-12);
  m = nearest(p.size(), get, .5, .09, 0., 10.);
  ASSERT_TRUE(m);
  EXPECT_EQ(m->index, 2u);
}

TEST(PathProgress, DegenerateAndFinalSegments)
{
  struct Point {double x,y;};
  const std::vector<Point> p{{0.,0.},{0.,0.},{1.,0.}};
  auto get = [&](std::size_t i) {return p[i];};
  using teb_local_planner::path_progress::nearest;
  auto m = nearest(p.size(), get, 1., 0., 0., 10.);
  ASSERT_TRUE(m);
  EXPECT_EQ(m->index, 2u);
  EXPECT_EQ(m->fraction, 0.);
  m = nearest(1, get, .1, .2, 0., 1.);
  ASSERT_TRUE(m);
  EXPECT_EQ(m->index, 0u);
  EXPECT_FALSE(nearest(0, get, 0., 0., 0., 1.));
}

TEST(PathProgress, CrossingTieRetainsEarliestProgress)
{
  struct Point {double x,y;};
  const std::vector<Point> p{{-1.,-1.},{1.,1.},{-1.,1.},{1.,-1.}};
  auto get = [&](std::size_t i) {return p[i];};
  const auto m = teb_local_planner::path_progress::nearest(p.size(), get, 0., 0., 0., 10.);
  ASSERT_TRUE(m);
  EXPECT_EQ(m->index, 0u);
  EXPECT_NEAR(m->fraction, .5, 1e-12);
}

TEST(HeadingAlignment, MotionGateHysteresisAndHardStop)
{
  MotionConfig c;
  MotionGate g;
  ASSERT_TRUE(c.valid());
  EXPECT_FALSE(g.update(.0,0.,1.,0.,c));
  EXPECT_FALSE(g.update(.0,0.,1.,.05,c));
  EXPECT_FALSE(g.update(.0,0.,1.,.05,c));
  EXPECT_TRUE(g.update(.0,0.,1.,.06,c));
  EXPECT_TRUE(g.update(.12,0.,1.,.05,c));
  EXPECT_TRUE(g.update(.12,0.,1.,.05,c));
  EXPECT_FALSE(g.update(.25,0.,1.,.05,c));
  EXPECT_FALSE(g.update(0.,0.,1.,.05,c));
  g.reset();
  EXPECT_FALSE(g.update(0.,0.,1.,.05,c));
  EXPECT_TRUE(g.update(0.,0.,1.,.16,c));
  EXPECT_FALSE(g.update(0.,-.06,1.,.05,c));
}

TEST(HeadingAlignment, SustainedDriftAndControlGapRequireReconfirmation)
{
  MotionConfig c;
  MotionGate g;
  g.update(0.,0.,-1.,0.,c);
  ASSERT_TRUE(g.update(0.,0.,-1.,.16,c));
  for (int i=0;i<10;++i) g.update(.20,0.,-1.,.05,c);
  EXPECT_FALSE(g.turning());
  g.reset();
  g.update(0.,0.,-1.,0.,c);
  ASSERT_TRUE(g.update(0.,0.,-1.,.16,c));
  EXPECT_FALSE(g.update(0.,0.,-1.,.21,c));
  c.resume_stop_speed=c.stop_speed;
  EXPECT_FALSE(c.valid());
  EXPECT_FALSE(g.update(0.,0.,-1.,.16,c));
}

TEST(HeadingAlignment, AngleSweepIndependentOfSpeed)
{
  EXPECT_EQ(rotationSampleCount(pi/2.,.5,.1),16.);
  EXPECT_EQ(rotationSampleCount(-pi/2.,.5,.1),16.);
  EXPECT_EQ(rotationSampleCount(0.,.5,.1),1.);
  EXPECT_LT(rotationSampleCount(pi,.5,0.),0.);
}
