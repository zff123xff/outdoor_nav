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
  opt.max_expansions=1; opt.tolerance=0.; opt.analytic_max_length=0.;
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

TEST(OmniAStar, DistanceProofImpliesClearSweep)
{
  std::vector<unsigned char> data(30*30,0);
  omni::Grid g{data.data(),30,30,0.,0.,.1,true};
  nav2_navfn_planner::sweep::Hit hit;
  int proved=0;
  for (int y=7;y<=23;y+=4) for (int x=7;x<=23;x+=4) {
    data[y*30+x]=254;
    omni::DistanceField field;
    ASSERT_TRUE(field.build(g,[]{return false;}));
    for (int k=0;k<72;k+=6) for (const auto m:omni::moves()) {
      for (const int stride:{1,4}) for (const double phase:{0.,.05}) {
        const omni::Pose p{1.5+phase,1.5-phase,k*omni::pi/36.};
        const omni::Pose q{p.x+.05*stride*m.dx,p.y+.05*stride*m.dy,
          p.yaw+m.dk*stride*omni::pi/36.};
        if (field.provesFree(p,q,std::hypot(.4,.265))) {
          ++proved;
          EXPECT_TRUE(nav2_navfn_planner::sweep::segment(g,p,q,.4,.265,hit));
        }
      }
    }
    data[y*30+x]=0;
  }
  EXPECT_GT(proved,0);
}

TEST(OmniAStar, FineLatticeFindsBetweenCellCentres)
{
  // 0.6 m wide horizontal corridor; padded width 0.55 m. Source
  // centre rows are outside the 0.05 m-wide feasible band.
  std::vector<unsigned char> data(60*40,254);
  for (int y=17;y<23;++y) for (int x=0;x<60;++x) {data[y*60+x]=0;}
  omni::Grid g{data.data(),60,40,0.,0.,.1,true};
  omni::Options opt; opt.max_seconds=5.; opt.analytic_max_length=0.; opt.tolerance=0.;
  auto res=omni::plan(g,{1.1,2.,0.},{4.9,2.,0.},.4,.275,opt);
  ASSERT_FALSE(res.path.empty());
  EXPECT_TRUE(omni::validPath(g,res.path,.4,.275));
  EXPECT_GT(res.fine_expanded,0);
  EXPECT_NEAR(res.path.back().x,4.9,1e-8);
  // Shift the corridor so no 0.2 m lattice ordinate fits.
  for (int y=0;y<40;++y) for (int x=0;x<60;++x) {
    data[y*60+x]=(y>=18 && y<24) ? 0 : 254;
  }
  opt.min_translation_resolution=.2; opt.coarse_resolution_ratio=1;
  EXPECT_TRUE(omni::plan(g,{1.1,2.1,0.},{4.9,2.1,0.},.4,.275,opt).path.empty());
  opt.min_translation_resolution=.05; opt.coarse_resolution_ratio=4;
  EXPECT_FALSE(omni::plan(g,{1.1,2.1,0.},{4.9,2.1,0.},.4,.275,opt).path.empty());
}

TEST(OmniAStar, OpenSpaceUsesCoarseAndParameterValidation)
{
  std::vector<unsigned char> data(100*100,0);
  omni::Grid g{data.data(),100,100,0.,0.,.1,true};
  omni::Options opt; opt.max_seconds=5.;
  auto res=omni::plan(g,{2.,5.,0.},{8.,5.,0.},.4,.265,opt);
  ASSERT_FALSE(res.path.empty());
  EXPECT_GT(res.coarse_expanded,0);
  EXPECT_TRUE(omni::validPath(g,res.path,.4,.265));
  opt.coarse_resolution_ratio=5; EXPECT_FALSE(opt.valid());
  opt.coarse_resolution_ratio=4; opt.min_rotation_resolution=.1; EXPECT_FALSE(opt.valid());
  opt.min_rotation_resolution=omni::pi/36.; opt.transition_coefficient=-1.; EXPECT_FALSE(opt.valid());
}


TEST(OmniAStar, MixedResolutionTransition)
{
  // Open rooms joined by a 0.6 m passage centred at y=2.1 (not a
  // coarse lattice point). Require checked transitions in both directions.
  std::vector<unsigned char> data(100*50,0);
  omni::Grid g{data.data(),100,50,0.,0.,.1,true};
  for (int y=0;y<50;++y) for (int x=40;x<60;++x) {
    if (y<18 || y>=24) {data[y*100+x]=254;}
  }
  omni::Options opt; opt.max_seconds=5.;opt.analytic_max_length=0.;opt.tolerance=0.;
  const auto res=omni::plan(g,{1.6,2.0,0.},{8.4,2.0,0.},.4,.275,opt);
  ASSERT_FALSE(res.path.empty());
  EXPECT_TRUE(omni::validPath(g,res.path,.4,.275));
  EXPECT_GT(res.coarse_expanded,0);
  EXPECT_GT(res.fine_expanded,0);
  bool fine_in_passage=false, coarse_after=false;
  for (std::size_t i=1;i<res.path.size();++i) {
    const auto p=res.path[i-1],q=res.path[i];
    const auto d=std::hypot(q.x-p.x,q.y-p.y);
    if (p.x>4.5 && p.x<5.5 && std::abs(p.y-2.1)<.026) {fine_in_passage=true;}
    if (p.x>7. && d>.19) {coarse_after=true;}
  }
  EXPECT_TRUE(fine_in_passage);
  EXPECT_TRUE(coarse_after);
}

TEST(OmniAStar, DistanceFieldUnknownAndMapBoundary)
{
  std::vector<unsigned char> data(20*20,0);
  data[10*20+10]=255;
  omni::Grid g{data.data(),20,20,0.,0.,.1,false};
  omni::DistanceField field;
  ASSERT_TRUE(field.build(g,[]{return false;}));
  EXPECT_NEAR(field.clearance({1.05,1.05,0.}),0.,1e-9);
  g.allow_unknown=true;
  ASSERT_TRUE(field.build(g,[]{return false;}));
  EXPECT_NEAR(field.clearance({1.05,1.05,0.}),.95,1e-9);
  EXPECT_NEAR(field.clearance({.01,1.,0.}),.01,1e-9);
  EXPECT_FALSE(field.build(g,[]{return true;}));
}
