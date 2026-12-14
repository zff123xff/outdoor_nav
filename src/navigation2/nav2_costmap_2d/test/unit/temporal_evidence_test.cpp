// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#include "gtest/gtest.h"
#include "nav2_costmap_2d/temporal_evidence.hpp"
using namespace nav2_costmap_2d::temporal_evidence;
constexpr int64_t s = 1000000000LL;

TEST(TemporalEvidence, SparseHitsAccumulateAndExpire)
{
  Cell c;
  c.hit(s, 2, .8, .8, 5, s/2);
  c.hit(s, 5, .8, .8, 5, s/2);
  EXPECT_FALSE(c.occupied);  // same timestamp cannot count again
  c.hit(s+s/10, 1, .8, .8, 5, s/2);
  EXPECT_FALSE(c.occupied);
  c.hit(s+s/5, 2, .8, .9, 5, s/2);
  EXPECT_TRUE(c.occupied);
  c.expire(10*s, s/2);
  EXPECT_TRUE(c.occupied);
  Cell pending;
  pending.hit(s, 4, .8, .8, 5, s/2);
  pending.hit(2*s, 1, .8, .8, 5, s/2);
  EXPECT_FALSE(pending.occupied);
}

TEST(TemporalEvidence, ClearingRequiresCompatibleIndependentFrames)
{
  Cell c;
  c.hit(s, 5, .8, 1.1, 5, s/2);
  c.freeRay(.8, .1);
  c.freeRay(1.1, .1);
  EXPECT_FALSE(c.applyFree(s, 3, s));  // hit wins in same frame
  c.free_flags = 0;
  c.freeRay(1.5, .1);
  EXPECT_FALSE(c.applyFree(s+s/10, 3, s));
  for (int i=1; i<=3; ++i) {
    c.free_flags = 0;
    c.freeRay(.8, .1);
    EXPECT_FALSE(c.applyFree(s+i*s/10, 3, s));  // only lower height
    c.freeRay(1.1, .1);
    EXPECT_EQ(c.applyFree(s+i*s/10, 3, s), i==3);
    EXPECT_FALSE(c.applyFree(s+i*s/10, 3, s));  // same timestamp
  }
}

TEST(TemporalEvidence, NewHitResetsClearingAndRollingShiftPreservesWorldCell)
{
  Cells grid;
  auto & c = grid[34];
  c.hit(s, 5, .9, .9, 5, s/2);
  c.freeRay(.9, .1);
  EXPECT_FALSE(c.applyFree(s+s/10, 3, s));
  c.hit(s+s/5, 1, .9, .9, 5, s/2);
  EXPECT_EQ(c.misses, 0);
  shift(grid, 10, 10, 2, 1);
  ASSERT_EQ(grid.count(22), 1u);
  EXPECT_TRUE(grid.at(22).occupied);
  shift(grid, 10, 10, 10, 0);
  EXPECT_TRUE(grid.empty());
  EXPECT_TRUE(fresh(s, s+s/10, s/2));
  EXPECT_FALSE(fresh(s, 2*s, s/2));
  EXPECT_FALSE(fresh(2*s, s, s/2));
}

TEST(TemporalEvidence, RearCropIsBoundedInAllThreeAxes)
{
  CropBox box;
  ASSERT_TRUE(box.valid());
  EXPECT_TRUE(box.contains(-.075, 0., 0.));
  EXPECT_TRUE(box.contains(-.15, -.075, .15));
  EXPECT_FALSE(box.contains(.01, 0., 0.));
  EXPECT_FALSE(box.contains(-.151, 0., 0.));
  EXPECT_FALSE(box.contains(-.075, .076, 0.));
  EXPECT_FALSE(box.contains(-.075, 0., -.151));
  box.max[0] = box.min[0];
  EXPECT_FALSE(box.valid());
  box.min.clear();
  EXPECT_FALSE(box.valid());
}
