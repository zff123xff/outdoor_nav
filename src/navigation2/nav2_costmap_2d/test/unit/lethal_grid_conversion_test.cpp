#include <gtest/gtest.h>
#include "nav2_costmap_2d/lethal_grid_conversion.hpp"

namespace nav2_costmap_2d
{
TEST(LethalGridConversion, OnlyLethalCellsAreOccupied)
{
  EXPECT_EQ(0, lethalCostToOccupancy(FREE_SPACE));
  EXPECT_EQ(0, lethalCostToOccupancy(1));
  EXPECT_EQ(0, lethalCostToOccupancy(INSCRIBED_INFLATED_OBSTACLE));
  EXPECT_EQ(100, lethalCostToOccupancy(LETHAL_OBSTACLE));
  EXPECT_EQ(-1, lethalCostToOccupancy(NO_INFORMATION));
}

TEST(LethalGridConversion, EveryCostValueHasExplicitPolicy)
{
  for (int value = 0; value <= 255; ++value) {
    const auto cost = static_cast<unsigned char>(value);
    const int8_t expected =
      value == LETHAL_OBSTACLE ? 100 :
      value == NO_INFORMATION ? -1 : 0;
    EXPECT_EQ(expected, lethalCostToOccupancy(cost)) << "cost=" << value;
  }
}
}  // namespace nav2_costmap_2d
