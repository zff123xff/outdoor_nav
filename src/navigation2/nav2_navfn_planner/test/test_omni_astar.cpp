// Copyright 2026 outdoor_nav contributors. Apache-2.0
#include <gtest/gtest.h>
#include "nav2_navfn_planner/omni_astar.hpp"
namespace omni = nav2_navfn_planner::omni;

TEST(OmniAStar, LateralPassage)
{
  // A 0.7 m opening across the wall fits the padded width (0.53 m)
  // but not the padded length (0.8 m). The start and goal face along Y.
  std::vector<unsigned char> data(60*40,0);
  omni::Grid g{data.data(),60,40,0.,0.,.1,true};
  for (int y=0;y<40;++y) for (int x=27;x<=32;++x) {
    if (y<17 || y>=24) {data[y*60+x]=254;}
  }
  omni::Options opt;
  opt.max_seconds=5.;
  opt.require_goal_heading=true;
  auto res=omni::plan(g,{1.55,2.05,omni::pi/2},{4.55,2.05,omni::pi/2},.4,.265,opt);
  ASSERT_FALSE(res.path.empty());
  EXPECT_TRUE(omni::validPath(g,res.path,.4,.265));
  EXPECT_NEAR(res.path.back().x,4.55,1e-8);
  EXPECT_NEAR(res.path.back().yaw,omni::pi/2,1e-8);
  bool turned=false;
  for (std::size_t i=1;i<res.path.size();++i) {
    const auto p=res.path[i-1], q=res.path[i];
    if (std::hypot(p.x-q.x,p.y-q.y)<1e-7 &&
      std::abs(omni::angle(p.yaw-q.yaw))>1e-4) {turned=true;}
  }
  EXPECT_TRUE(turned);
}

TEST(OmniAStar, SidewaysWithoutRotating)
{
  std::vector<unsigned char> data(60*40,0);
  omni::Grid g{data.data(),60,40,0.,0.,.1,true};
  omni::Options opt;
  opt.lateral_weight=0.; opt.require_goal_heading=true; opt.max_seconds=5.;
  auto res=omni::plan(g,{1.55,1.05,0.},{1.55,2.55,0.},.4,.265,opt);
  ASSERT_FALSE(res.path.empty());
  for (const auto p:res.path) {EXPECT_NEAR(p.yaw,0.,1e-8);}
  EXPECT_TRUE(omni::validPath(g,res.path,.4,.265));
}

TEST(OmniAStar, SoftCostsAndUnknown)
{
  std::vector<unsigned char> data(40*40,253);
  omni::Grid g{data.data(),40,40,0.,0.,.1,true};
  omni::Options opt; opt.max_seconds=5.;
  auto res=omni::plan(g,{1.05,2.05,0.},{2.95,2.05,0.},.4,.265,opt);
  ASSERT_FALSE(res.path.empty());
  for (int y=0;y<40;++y) {data[y*40+20]=255;}
  EXPECT_FALSE(omni::plan(g,{1.05,2.05,0.},{2.95,2.05,0.},.4,.265,opt).path.empty());
  g.allow_unknown=false; opt.max_expansions=5000;
  EXPECT_TRUE(omni::plan(g,{1.05,2.05,0.},{2.95,2.05,0.},.4,.265,opt).path.empty());
}

TEST(OmniAStar, RejectSweptCollisionAndBoundary)
{
  std::vector<unsigned char> data(40*40,0);
  omni::Grid g{data.data(),40,40,0.,0.,.1,true};
  data[20*40+20]=254;
  EXPECT_FALSE(omni::validPath(g,{{1.,2.05,0.},{3.,2.05,0.}},.4,.265));
  EXPECT_FALSE(omni::validPath(g,{{.1,.1,0.}},.4,.265));
}

TEST(OmniAStar, ExactTurnAndBoundedFailure)
{
  std::vector<unsigned char> data(40*40,0);
  omni::Grid g{data.data(),40,40,0.,0.,.1,true};
  omni::Options opt; opt.require_goal_heading=true;
  const auto res=omni::plan(g,{2.,2.,0.},{2.,2.,omni::pi/2},.4,.265,opt);
  ASSERT_FALSE(res.path.empty());
  EXPECT_NEAR(res.path.back().yaw,omni::pi/2,1e-8);
  opt.max_expansions=1; opt.tolerance=0.;
  EXPECT_TRUE(omni::plan(g,{1.,1.,0.},{3.,3.,0.},.4,.265,opt).path.empty());
}

TEST(OmniAStar, SoftPenaltyPrefersWideCorridor)
{
  std::vector<unsigned char> data(70*50,0);
  omni::Grid g{data.data(),70,50,0.,0.,.1,true};
  for (int y=0;y<50;++y) for (int x=30;x<40;++x) {
    if (y>=20 && y<27) {data[y*70+x]=252;}
    else if (y<32 || y>=44) {data[y*70+x]=254;}
  }
  omni::Options opt; opt.max_seconds=5.; opt.cost_weight=8.;
  auto res=omni::plan(g,{1.55,2.35,0.},{5.55,2.35,0.},.4,.265,opt);
  ASSERT_FALSE(res.path.empty());
  bool wide=false;
  for (const auto p:res.path) if (p.x>3.2 && p.x<3.8 && p.y>3.2) {wide=true;}
  EXPECT_TRUE(wide);
  EXPECT_TRUE(omni::validPath(g,res.path,.4,.265));
}

TEST(OmniAStar, FreeMaskImpliesClearSweep)
{
  std::vector<unsigned char> data(30*30,0);
  omni::Grid g{data.data(),30,30,0.,0.,.1,true};
  nav2_navfn_planner::sweep::Hit hit;
  for (int k=0;k<36;k+=3) for (const auto m:omni::moves()) {
    const double angle=k*omni::pi/18.;
    auto mask=omni::makeMask(.4,.265,.1,angle,m,omni::pi/18.);
    for (int y=-6;y<=6;++y) for (int x=-6;x<=6;++x) {
      if (std::find(mask.begin(),mask.end(),std::make_pair(x,y))!=mask.end()) {continue;}
      const int index=(15+y)*30+15+x;
      data[index]=254;
      EXPECT_TRUE(nav2_navfn_planner::sweep::segment(g,{1.55,1.55,angle},
        {1.55+.1*m.dx,1.55+.1*m.dy,angle+m.dk*omni::pi/18.},.4,.265,hit));
      data[index]=0;
    }
  }
}
