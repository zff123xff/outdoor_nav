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
