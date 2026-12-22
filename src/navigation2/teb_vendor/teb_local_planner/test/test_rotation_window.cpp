// Copyright 2026 outdoor_nav contributors. BSD-3-Clause
#include <gtest/gtest.h>
#include <vector>
#include "teb_local_planner/path_progress.h"
namespace pp = teb_local_planner::path_progress;
struct Pose {double x,y,yaw;};

TEST(RotationWindow, WaitForTurnBeforePositionProgress)
{
  const std::vector<Pose> guide{{0,0,0},{1,0,0},{1,0,.4},{1,0,.8},{2,0,.8}};
  const auto get=[&](std::size_t i){return guide[i];};
  auto w=pp::rotationWindow(guide.size(),get,.5,0,0,.08,.08);
  EXPECT_EQ(w.begin,0u); EXPECT_EQ(w.end,2u); EXPECT_FALSE(w.turning);
  w=pp::rotationWindow(guide.size(),get,1,0,.4,.08,.08);
  EXPECT_EQ(w.begin,1u); EXPECT_EQ(w.end,4u); EXPECT_TRUE(w.turning);
  w=pp::rotationWindow(guide.size(),get,1,0,.79,.08,.08);
  EXPECT_EQ(w.begin,3u); EXPECT_EQ(w.end,5u); EXPECT_FALSE(w.turning);
}

TEST(RotationWindow, AcrossPiAndLongTurns)
{
  const std::vector<Pose> guide{{0,0,3.0},{0,0,-3.0},{0,0,-2.5},{1,0,-2.5}};
  const auto get=[&](std::size_t i){return guide[i];};
  auto w=pp::rotationWindow(guide.size(),get,0,0,3.1,.08,.08);
  EXPECT_EQ(w.end,3u); EXPECT_TRUE(w.turning);
  w=pp::rotationWindow(guide.size(),get,0,0,-2.5,.08,.08);
  EXPECT_EQ(w.begin,2u); EXPECT_FALSE(w.turning);
}

TEST(RotationWindow, ActiveTurnDoesNotChangeTargetOnSmallXYDrift)
{
  const std::vector<Pose> guide{{1,0,0},{1,0,.4},{1,0,.8},{2,0,.8}};
  const auto get=[&](std::size_t i){return guide[i];};
  auto w=pp::rotationWindow(guide.size(),get,1.07,0,.4,.08,.08);
  ASSERT_TRUE(w.turning);
  w=pp::rotationWindow(guide.size(),get,1.09,0,.45,.08,.08,true);
  EXPECT_TRUE(w.turning); EXPECT_EQ(w.end,3u);
  w=pp::rotationWindow(guide.size(),get,1.09,0,.79,.08,.08,true);
  EXPECT_FALSE(w.turning); EXPECT_EQ(w.begin,2u);
  w=pp::rotationWindow(guide.size(),get,1.17,0,.4,.08,.08,true);
  EXPECT_FALSE(w.turning); EXPECT_EQ(w.end,1u);
}

TEST(RotationSeed, RemovePassedYawButKeepRemainingWaypoints)
{
  const std::vector<double> yaw{0.,.2,.4,.6,.8};
  const auto get=[&](std::size_t i){return yaw[i];};
  EXPECT_EQ(pp::passedRotationSamples(yaw.size(),get,.45,.8),2u);
  EXPECT_EQ(pp::passedRotationSamples(yaw.size(),get,.6,.8),3u);
  EXPECT_EQ(pp::passedRotationSamples(yaw.size(),get,.9,.8),3u);
  EXPECT_EQ(pp::passedRotationSamples(yaw.size(),get,-.1,.8),0u);
}

TEST(RotationSeed, ClockwiseAcrossPi)
{
  const std::vector<double> yaw{-3.0,3.1,2.9,2.7};
  const auto get=[&](std::size_t i){return yaw[i];};
  EXPECT_EQ(pp::passedRotationSamples(yaw.size(),get,3.0,2.7),1u);
  EXPECT_EQ(pp::passedRotationSamples(yaw.size(),get,2.85,2.7),2u);
  EXPECT_EQ(pp::passedRotationSamples(yaw.size(),get,-3.1,2.7),0u);
}
