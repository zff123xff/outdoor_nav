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
