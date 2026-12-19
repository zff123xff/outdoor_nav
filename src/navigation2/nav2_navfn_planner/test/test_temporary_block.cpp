#include <gtest/gtest.h>
#include <vector>
#include "nav2_navfn_planner/temporary_block.hpp"

namespace tb = nav2_navfn_planner::temporary_block;

TEST(TemporaryBlock, Repeat)
{
  struct Point {double x, y;};
  std::vector<Point> p{{0., 0.}, {1., 0.}};
  EXPECT_FALSE(tb::repeated(p, 0, .3));
  p.push_back({.3, 0.});
  EXPECT_TRUE(tb::repeated(p, 0, .3));
  EXPECT_TRUE(tb::repeated(p, 2, .3));
  EXPECT_FALSE(tb::repeated(p, 1, .3));
}

TEST(TemporaryBlock, Grid)
{
  unsigned char grid[121] = {};
  int start[] = {1, 1}, goal[] = {9, 9};
  grid[56] = 254;
  EXPECT_FALSE(tb::apply(grid, 11, 11, 5, 5, start, goal, 0., 254));
  EXPECT_EQ(grid[60], 253);
  EXPECT_TRUE(tb::apply(grid, 11, 11, 5, 5, start, goal, 3., 254));
  EXPECT_EQ(grid[63], 254);
  EXPECT_EQ(grid[64], 0);
  EXPECT_FALSE(tb::apply(grid, 11, 11, 0, 0, start, goal, 3., 254));
  EXPECT_FALSE(tb::apply(grid, 11, 11, 10, 10, start, goal, 3., 254));
  EXPECT_FALSE(tb::apply(grid, 11, 11, 1, 5, start, goal, 0., 254));
  EXPECT_EQ(grid[56], 254);
  EXPECT_EQ(grid[58], 254);
}
