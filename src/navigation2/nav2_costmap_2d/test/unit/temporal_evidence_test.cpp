// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#include "gtest/gtest.h"
#include "nav2_costmap_2d/temporal_evidence.hpp"
using namespace nav2_costmap_2d::temporal_evidence;
constexpr int64_t s = 1000000000LL;

TEST(TemporalEvidence, SparseHitsAccumulateAndExpire)
{
  Cell c;
  c.hit(s, 2, {8}, 5, s/2);
  c.hit(s, 5, {8}, 5, s/2);
  EXPECT_FALSE(c.occupied);
  c.hit(s+s/10, 1, {8}, 5, s/2);
  EXPECT_FALSE(c.occupied);
  c.hit(s+s/5, 2, {8, 9}, 5, s/2);
  EXPECT_TRUE(c.occupied);
  c.expire(10*s, s/2);
  EXPECT_TRUE(c.occupied);
  EXPECT_EQ(c.bands.size(), 2u);
  Cell pending;
  pending.hit(s, 4, {8}, 5, s/2);
  pending.hit(2*s, 1, {8}, 5, s/2);
  EXPECT_FALSE(pending.occupied);
}

TEST(TemporalEvidence, BandsClearIndependentlyAcrossFreshFrames)
{
  Cell c;
  c.hit(s, 5, {8, 11}, 5, s/2);
  c.freeRay(.85, .1);
  c.freeRay(1.15, .1);
  EXPECT_FALSE(c.applyFree(s, 3, s));
  c.resetFrame();
  c.freeRay(1.5, .1);
  EXPECT_FALSE(c.applyFree(s+s/10, 3, s));
  for (int i=1; i<=3; ++i) {
    c.resetFrame();
    c.freeRay(.85, .1);
    EXPECT_FALSE(c.applyFree(s+i*s/5, 3, s));
    EXPECT_FALSE(c.applyFree(s+i*s/5, 3, s));
  }
  ASSERT_EQ(c.bands.size(), 1u);
  EXPECT_EQ(c.bands.front().bin, 11);
  for (int i=1; i<=3; ++i) {
    c.resetFrame();
    c.freeRay(1.15, .1);
    EXPECT_EQ(c.applyFree(2*s+i*s/5, 3, s), i==3);
    EXPECT_FALSE(c.applyFree(2*s+i*s/5, 3, s));
  }
}

TEST(TemporalEvidence, NoBlindExpiryAndMissGapResetsEvidence)
{
  Cell c;
  c.hit(s, 5, {8, 11}, 5, s/2);
  c.expire(50*s, s/2);
  EXPECT_TRUE(c.occupied);
  c.resetFrame();
  EXPECT_FALSE(c.applyFree(50*s, 3, s));
  for (int i=1; i<=2; ++i) {
    c.resetFrame();
    c.freeRay(.85, .1);
    EXPECT_FALSE(c.applyFree(50*s+i*s/10, 3, s));
  }
  c.resetFrame();
  c.freeRay(.85, .1);
  EXPECT_FALSE(c.applyFree(52*s, 3, s));
  EXPECT_EQ(c.bands.size(), 2u);
}

TEST(TemporalEvidence, NewHitResetsClearingAndRollingShiftPreservesWorldCell)
{
  Cells grid;
  auto & c = grid[34];
  c.hit(s, 5, {9}, 5, s/2);
  c.freeRay(.95, .1);
  EXPECT_FALSE(c.applyFree(s+s/10, 3, s));
  c.hit(s+s/5, 1, {9}, 5, s/2);
  EXPECT_EQ(c.bands.front().misses, 0);
  EXPECT_FALSE(c.applyFree(s+s/5, 3, s));
  shift(grid, 10, 10, 2, 1);
  ASSERT_EQ(grid.count(22), 1u);
  EXPECT_TRUE(grid.at(22).occupied);
  shift(grid, 10, 10, 10, 0);
  EXPECT_TRUE(grid.empty());
  EXPECT_TRUE(fresh(s, s+s/10, s/2));
  EXPECT_FALSE(fresh(s, 2*s, s/2));
  EXPECT_FALSE(fresh(2*s, s, s/2));
}

TEST(TemporalEvidence, SparseFarEvidenceAndIndependentHitVeto)
{
  Cell c;
  c.hit(s, 5, {8, 11}, 5, s/2);
  for (int i = 1; i <= 3; ++i) {
    const auto now = s + i * 3 * s;
    c.resetFrame();
    c.hit(now, 1, {11}, 5, s/2);
    c.freeSegment(.82, .89, .1);
    c.freeSegment(1.12, 1.18, .1);
    EXPECT_FALSE(c.applyFree(now, 3, static_cast<int64_t>(clearGap(15, 1)*s)));
  }
  ASSERT_EQ(c.bands.size(), 1u);
  EXPECT_EQ(c.bands.front().bin, 11);
  EXPECT_EQ(c.bands.front().misses, 0);
  EXPECT_EQ(clearGap(3, 1), 1);
  EXPECT_EQ(clearGap(8, 1), 2);
  EXPECT_EQ(clearGap(25, 1), 6);
}

TEST(TemporalEvidence, ExactRayIntervalAndNoAdjacentHeightClearing)
{
  Cell c;
  c.hit(s, 5, {8, 9}, 5, s/2);
  c.resetFrame();
  c.freeRay(.85, .1);
  EXPECT_FALSE(c.applyFree(2*s, 1, s));
  ASSERT_EQ(c.bands.size(), 1u);
  EXPECT_EQ(c.bands.front().bin, 9);
  c.resetFrame();
  c.freeSegment(.87, .93, .1);
  EXPECT_TRUE(c.applyFree(3*s, 1, s));

  std::vector<unsigned int> indices;
  std::vector<double> entries, exits;
  traceXY(.05, .05, 1., 0., .23, .1, 5, 5,
    [&](unsigned int i, double a, double b) {
      indices.push_back(i); entries.push_back(a); exits.push_back(b);
    });
  EXPECT_EQ(indices, (std::vector<unsigned int>{0, 1, 2}));
  EXPECT_NEAR(entries[1], .05, 1e-12);
  EXPECT_NEAR(exits.back(), .23, 1e-12);
  indices.clear();
  const double d = std::sqrt(.5);
  traceXY(.05, .05, d, d, .25, .1, 5, 5,
    [&](unsigned int i, double, double) {indices.push_back(i);});
  EXPECT_EQ(indices, (std::vector<unsigned int>{0, 6, 12}));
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

TEST(TemporalEvidence, SlidingWindowCountsDistinctScansAndClearsExpiredCells)
{
  using Hit = WindowHit;
  std::unordered_map<unsigned int, Hit> hits{{3, {3, {}, {}}}};
  ScanWindow window;
  Cells cells;
  std::vector<int> changes;
  auto scan = [&](int64_t stamp) {
      window.update(cells, hits, stamp, 10, s, 5,
        [&](unsigned int idx, bool on) {changes.push_back(on ? int(idx) : -int(idx));}, 0, s, []() {});
    };
  scan(s);
  scan(s);
  EXPECT_TRUE(changes.empty());
  scan(s + 1);
  hits.clear();
  for (int i = 2; i < 10; ++i) {scan(s + i);}
  EXPECT_EQ(changes, (std::vector<int>{3}));
  scan(s + 10);
  EXPECT_EQ(changes, (std::vector<int>{3, -3}));
  scan(s + 11);
  EXPECT_TRUE(cells.empty());
  hits[3] = {5, {}, {}};
  scan(2*s);
  hits.clear();
  shift(cells, 10, 10, 1, 0);
  scan(3*s);
  EXPECT_EQ(changes.back(), -2);
  EXPECT_TRUE(cells.empty());
}

struct HybridScans
{
  ScanWindow window;
  Cells cells;
  std::vector<int> changes;

  void scan(int tick, int low, int high, bool ray)
  {
    std::unordered_map<unsigned int, WindowHit> hits;
    for (int i = 0; i < low; ++i) {hits[3].add(2, 5);}
    for (int i = 0; i < high; ++i) {hits[3].add(8, 5);}
    window.update(cells, hits, s + tick * (s / 10), 10, s, 5,
      [&](unsigned int idx, bool on) {changes.push_back(on ? int(idx) : -int(idx));},
      2, s, [&]() {
        if (ray && cells.count(3)) {
          cells.at(3).freeSegment(0.22, 0.26, 0.05);
          cells.at(3).freeRay(0.25, 0.05);
        }
      });
  }
};

TEST(TemporalEvidence, HybridDuplicateOcclusionAndHitBreakStreak)
{
  HybridScans h;
  h.scan(0, 5, 0, false);
  h.scan(1, 0, 0, true);
  h.scan(1, 0, 0, true);
  h.scan(2, 0, 0, false);
  h.scan(3, 0, 0, true);
  h.scan(4, 1, 0, true);
  h.scan(5, 0, 0, true);
  EXPECT_EQ(h.changes, (std::vector<int>{3}));
  h.scan(6, 0, 0, true);
  EXPECT_TRUE(h.cells.empty());
  EXPECT_EQ(h.changes, (std::vector<int>{3, -3}));
}

TEST(TemporalEvidence, HybridKeepsHighBandUntilExpiry)
{
  HybridScans h;
  h.scan(0, 7, 5, false);
  h.scan(1, 0, 0, true);
  h.scan(2, 0, 0, true);
  ASSERT_EQ(h.cells.at(3).bands.size(), 1u);
  EXPECT_EQ(h.cells.at(3).bands.front().bin, 8);
  EXPECT_TRUE(h.cells.at(3).occupied);
  h.scan(10, 0, 0, false);
  EXPECT_TRUE(h.cells.empty());
  EXPECT_EQ(h.changes, (std::vector<int>{3, -3}));
}

TEST(TemporalEvidence, HybridRecountsOnlyRemainingHits)
{
  HybridScans h;
  h.scan(0, 3, 2, false);
  h.scan(1, 0, 0, true);
  h.scan(2, 0, 1, true);
  EXPECT_FALSE(h.cells.at(3).occupied);
  h.scan(3, 0, 2, false);
  EXPECT_EQ(h.changes, (std::vector<int>{3, -3, 3}));
}
