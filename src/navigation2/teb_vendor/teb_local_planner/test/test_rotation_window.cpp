// Copyright 2026 outdoor_nav contributors. BSD-3-Clause
// Regression tests for the former rotation-window truncation.
#include <gtest/gtest.h>
#include <vector>
#include "teb_local_planner/path_progress.h"
namespace pp = teb_local_planner::path_progress;
using Pose = pp::GuidePose;

TEST(SE2Progress, TurnSamplesRemainPartOfFullGuide)
{
  const std::vector<Pose> guide{{0,0,0},{0,0,.4},{0,0,.8},{1,0,.8},{2,0,.8}};
  const auto get=[&](std::size_t i){return guide[i];};
  auto match=pp::nearestSE2(guide.size(),get,{0,0,.2},0.,10.);
  ASSERT_TRUE(match);
  EXPECT_EQ(match->index,0u); EXPECT_NEAR(match->fraction,.5,1e-9);
  EXPECT_EQ(guide.size()-match->index,5u);
  match=pp::nearestSE2(guide.size(),get,{0,0,.6},0.,10.);
  ASSERT_TRUE(match);
  EXPECT_EQ(match->index,1u); EXPECT_NEAR(match->fraction,.5,1e-9);
  EXPECT_EQ(guide.size()-match->index,4u);
}

TEST(SE2Progress, DriftDoesNotResetYawOrReturnToOldAnchor)
{
  const std::vector<Pose> guide{{0,0,0},{0,0,.4},{0,0,.8},{1,0,.8}};
  const auto get=[&](std::size_t i){return guide[i];};
  auto match=pp::nearestSE2(guide.size(),get,{0,.17,.6},0.,10.);
  ASSERT_TRUE(match);
  EXPECT_EQ(match->index,1u); EXPECT_NEAR(match->fraction,.5,1e-9);
  EXPECT_NEAR(match->distance,.17,1e-9);
  match=pp::nearestSE2(guide.size()-1,[&](std::size_t i){return guide[i+1];},
    {0,.17,.1},.5,10.);
  ASSERT_TRUE(match);
  EXPECT_EQ(match->index,0u); EXPECT_NEAR(match->fraction,.5,1e-9);
}

TEST(SE2Progress, ClockwiseAndCounterclockwiseAcrossPi)
{
  for (double sign : {-1.,1.}) {
    const std::vector<Pose> guide{{0,0,sign*3.0},{0,0,sign*-3.0},
      {0,0,sign*-2.5},{1,0,sign*-2.5}};
    const auto get=[&](std::size_t i){return guide[i];};
    const auto match=pp::nearestSE2(guide.size(),get,{0,0,sign*-3.1},0.,10.);
    ASSERT_TRUE(match); EXPECT_EQ(match->index,0u);
    EXPECT_NEAR(match->fraction, pp::wrapYaw(-3.1-3.)/pp::wrapYaw(-3.-3.),1e-9);
  }
}

TEST(SE2Progress, ForwardLimitAndOrdinaryPath)
{
  const std::vector<Pose> guide{{0,0,0},{0,0,1.},{1,0,1.},{2,0,1.}};
  const auto get=[&](std::size_t i){return guide[i];};
  auto match=pp::nearestSE2(guide.size(),get,{2,0,1.},0.,.125);
  ASSERT_TRUE(match);
  EXPECT_EQ(match->index,0u); EXPECT_NEAR(match->fraction,.5,1e-9);
  match=pp::nearestSE2(guide.size(),get,{1.4,0,1.},0.,10.);
  ASSERT_TRUE(match);
  EXPECT_EQ(match->index,2u); EXPECT_NEAR(match->fraction,.4,1e-9);
}

TEST(SE2Progress, FinalRotationAndSinglePoint)
{
  const std::vector<Pose> guide{{0,0,0},{1,0,0},{1,0,1.}};
  const auto get=[&](std::size_t i){return guide[i];};
  auto match=pp::nearestSE2(guide.size(),get,{1,0,.4},0.,10.);
  ASSERT_TRUE(match); EXPECT_EQ(match->index,1u); EXPECT_NEAR(match->fraction,.4,1e-9);
  match=pp::nearestSE2(1,get,{1,0,.4},0.,10.);
  ASSERT_TRUE(match); EXPECT_EQ(match->index,0u);
}

TEST(SE2Progress, RejectsNonfiniteYaw)
{
  const std::vector<Pose> guide{{0,0,0},{0,0,std::numeric_limits<double>::quiet_NaN()}};
  EXPECT_FALSE(pp::nearestSE2(guide.size(),[&](std::size_t i){return guide[i];},{0,0,0},0.,1.));
}
