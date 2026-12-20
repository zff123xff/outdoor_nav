// Copyright 2026 outdoor_nav contributors. Apache-2.0
#include <gtest/gtest.h>
#include "nav2_navfn_planner/rectangle_sweep.hpp"

namespace
{
using namespace nav2_navfn_planner::sweep;
struct Scene
{
  std::vector<unsigned char> cells = std::vector<unsigned char>(60*60, 0);
  Grid g{cells.data(),60,60,-3.,-3.,.1,true};
  Hit hit;
  void walls()
  {
    for (int x = 0; x < 60; ++x) {
      cells[26*60+x] = cells[34*60+x] = 254;
    }
  }
  bool ok(const std::vector<Pose> & path) {return check(g,path,.4,.265,hit);}
};

TEST(RectangleSweep, NarrowStraightButNotTurn)
{
  Scene s;
  s.walls();
  EXPECT_TRUE(s.ok({{-2.,.05,0.},{2.,.05,0.}}));
  EXPECT_FALSE(s.ok({{-2.,.05,0.},{2.,.05,1.57079632679}}));
  EXPECT_FALSE(s.ok({{0.,.05,0.},{0.,.05,1.57079632679}}));
}

TEST(RectangleSweep, RotationClipsCornerBetweenClearEnds)
{
  Scene s;
  s.cells[33*60+33] = 254;
  const Pose a{0.,0.,0.}, b{0.,0.,1.57079632679};
  EXPECT_TRUE(s.ok({a}));
  EXPECT_TRUE(s.ok({b}));
  EXPECT_FALSE(s.ok({a,b}));
  EXPECT_EQ(s.hit.x,33);
  EXPECT_EQ(s.hit.y,33);
}

TEST(RectangleSweep, MidSegmentAndUnknownPolicy)
{
  Scene s;
  const std::vector<Pose> path{{-2.,0.,0.},{2.,0.,0.}};
  auto & obstacle = s.cells[32*60+30];
  obstacle = 254;
  EXPECT_FALSE(s.ok(path));
  obstacle = 253;
  EXPECT_TRUE(s.ok(path));
  obstacle = 255;
  EXPECT_TRUE(s.ok(path));
  s.g.allow_unknown = false;
  EXPECT_FALSE(s.ok(path));
}

TEST(RectangleSweep, BoundsDuplicatesAndYawWrap)
{
  Scene s;
  s.walls();
  EXPECT_TRUE(s.ok({{0.,.05,3.13},{0.,.05,-3.13}}));
  EXPECT_FALSE(s.ok({{-2.8,.05,0.}}));
  EXPECT_FALSE(s.ok({}));
  EXPECT_FALSE(s.ok({{0.,.05,NAN}}));
}

TEST(RectangleSweep, RightAngleBend)
{
  Scene s;
  s.cells[32*60+27] = 254;
  EXPECT_FALSE(s.ok({{-2.,0.,0.},{0.,0.,0.},{0.,2.,1.57079632679}}));
  s.cells[32*60+27] = 0;
  EXPECT_TRUE(s.ok({{-2.,0.,0.},{0.,0.,0.},{0.,2.,1.57079632679}}));
}
TEST(RectangleSweep, NavFnVerticalGuideUsesCheckedHeading)
{
  Scene s;
  for (int y = 0; y < 60; ++y) {
    s.cells[y*60+26] = s.cells[y*60+34] = 254;
  }
  const double pi = std::acos(-1.);
  const std::vector<Pose> raw{{.05,-2.,pi/2},{.05,-1.,0.},{.05,0.,0.},
    {.05,1.,0.},{.05,2.,pi/2}};
  EXPECT_FALSE(checkOriented(s.g,raw,.4,.265,s.hit));
  const auto guide = tangentPath(raw,s.g.res);
  ASSERT_EQ(guide.size(),raw.size()+2);
  for (const auto & p : guide) {EXPECT_NEAR(p.yaw,pi/2,1e-9);}
  EXPECT_TRUE(checkOriented(s.g,guide,.4,.265,s.hit));
}

TEST(RectangleSweep, NavFnPublishesEndpointRotations)
{
  Scene s;
  const double pi = std::acos(-1.);
  const std::vector<Pose> raw{{-2.,0.,pi/2},{0.,0.,0.},{2.,0.,-pi/2}};
  const auto guide = tangentPath(raw,s.g.res);
  ASSERT_EQ(guide.size(),raw.size()+2);
  EXPECT_NEAR(guide.front().yaw,pi/2,1e-9);
  EXPECT_NEAR(guide[1].yaw,0.,1e-9);
  EXPECT_EQ(guide[0].x,guide[1].x);
  EXPECT_EQ(guide[guide.size()-2].x,guide.back().x);
  EXPECT_NEAR(guide.back().yaw,-pi/2,1e-9);
  EXPECT_TRUE(checkOriented(s.g,guide,.4,.265,s.hit));
  // A blocked terminal rotation remains a hard failure.
  s.walls();
  EXPECT_FALSE(checkOriented(s.g,guide,.4,.265,s.hit));
  EXPECT_TRUE(tangentPath(raw,0.).empty());
}
}  // namespace
