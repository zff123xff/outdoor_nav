// Copyright (c) 2026 outdoor_nav contributors.
#pragma once

#include <cstdint>
#include "nav2_costmap_2d/cost_values.hpp"

namespace nav2_costmap_2d
{

// Convert the master costmap to an OccupancyGrid that displays only lethal
// cells. Soft and inscribed costs become free; unknown remains unknown.
inline int8_t lethalCostToOccupancy(const unsigned char cost) noexcept
{
  if (cost == LETHAL_OBSTACLE) {
    return 100;
  }
  if (cost == NO_INFORMATION) {
    return -1;
  }
  return 0;
}

}  // namespace nav2_costmap_2d
