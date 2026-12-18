#include <gtest/gtest.h>
#include <limits>
#include "teb_local_planner/collision_horizon.h"

using teb_local_planner::CollisionHorizon;
using teb_local_planner::commandSweepHorizon;

TEST(CollisionHorizon, AdvancesToNextVertexAndBoundsExtension)
{
  CollisionHorizon h;
  EXPECT_DOUBLE_EQ(h.effective(3.), 3.);
  EXPECT_TRUE(h.extend(3., 3.1, true, true));
  EXPECT_DOUBLE_EQ(h.effective(3.), 3.5);
  EXPECT_TRUE(h.extend(3., 4.3, true, true));
  EXPECT_DOUBLE_EQ(h.effective(3.), 4.3);
  EXPECT_TRUE(h.extend(3., 5.9, true, true));
  EXPECT_DOUBLE_EQ(h.effective(3.), 5.9);
  EXPECT_TRUE(h.extend(3., 6., true, true));
  EXPECT_DOUBLE_EQ(h.effective(3.), 6.);
  EXPECT_FALSE(h.extend(3., 6.1, true, true));
  EXPECT_TRUE(h.extended(3.));
  h.reset();
  EXPECT_FALSE(h.extended(3.));
  EXPECT_DOUBLE_EQ(h.effective(3.), 3.);
}

TEST(CollisionHorizon, RejectsUnsafeStartNonLethalFailureAndMapEnd)
{
  CollisionHorizon h;
  EXPECT_FALSE(h.extend(3., 3.1, false, true));
  EXPECT_FALSE(h.extend(3., 3.1, true, false));
  EXPECT_FALSE(h.extend(3., 0., true, true));
  EXPECT_FALSE(h.extend(3., 6.1, true, true));
  EXPECT_FALSE(h.extend(3., 3., true, true));
  EXPECT_FALSE(h.extend(-1., 4., true, true));
  EXPECT_FALSE(h.extend(3., std::numeric_limits<double>::quiet_NaN(), true, true));
  EXPECT_DOUBLE_EQ(h.effective(3.), 3.);
  EXPECT_DOUBLE_EQ(h.effective(-1.), -1.);
}

TEST(CommandSweepHorizon, ExactlyOneConfiguredCycle)
{
  EXPECT_DOUBLE_EQ(commandSweepHorizon(10.), 0.1);
  EXPECT_DOUBLE_EQ(commandSweepHorizon(20.), 0.05);
  EXPECT_DOUBLE_EQ(commandSweepHorizon(5.), 0.2);
  EXPECT_DOUBLE_EQ(commandSweepHorizon(0.), 0.);
  EXPECT_DOUBLE_EQ(commandSweepHorizon(-10.), 0.);
  EXPECT_DOUBLE_EQ(commandSweepHorizon(std::numeric_limits<double>::infinity()), 0.);
  EXPECT_DOUBLE_EQ(commandSweepHorizon(std::numeric_limits<double>::quiet_NaN()), 0.);
}

TEST(CollisionHorizon, SearchesForwardThenBackWithoutReplacingMissionGoal)
{
  const std::vector<double> arc{0., 0.3, 2.8, 3., 3.2, 4., 6.1};
  CollisionHorizon h;
  EXPECT_EQ(h.selectEndpoint(arc, 3, 3., false, [](auto i) {return i == 5;}), 5u);
  EXPECT_DOUBLE_EQ(h.effective(3.), 4.);
  h.reset();
  EXPECT_EQ(h.selectEndpoint(arc, 3, 3., false, [](auto i) {return i < 3;}), 2u);
  EXPECT_EQ(h.selectEndpoint(arc, 3, 3., false, [](auto i) {return i < 2 || i == 6;}), 3u);
  EXPECT_EQ(h.selectEndpoint(arc, 6, 3., true, [](auto i) {return i < 6;}), 6u);
  EXPECT_EQ(h.selectEndpoint(arc, 3, 3., false, [](auto) {return true;}), 3u);
}

TEST(CollisionHorizon, BoundsRetriesAndDecaysAfterSuccess)
{
  CollisionHorizon h;
  EXPECT_TRUE(h.extend(3., 4., true, true));
  for (int i = 0; i < 4; ++i) h.accepted();
  EXPECT_DOUBLE_EQ(h.effective(3.), 4.);
  EXPECT_TRUE(h.retryCollision(true));
  EXPECT_FALSE(h.retryCollision(true));
  for (int i = 0; i < 5; ++i) h.accepted();
  EXPECT_DOUBLE_EQ(h.effective(3.), 3.5);
  EXPECT_FALSE(h.retryCollision(false));
  EXPECT_TRUE(h.retryCollision(true));
  h.reset();
  EXPECT_TRUE(h.retryCollision(true));
}

TEST(CollisionHorizon, BacktrackingReleasesBlockedExtension)
{
  CollisionHorizon h;
  EXPECT_TRUE(h.extend(3., 6., true, true));
  const std::vector<double> arc{0., 2., 3., 4., 5., 6.};
  EXPECT_EQ(h.selectEndpoint(arc, 5, 3., false, [](auto i) {return i == 3;}), 3u);
  EXPECT_DOUBLE_EQ(h.effective(3.), 4.);
}
