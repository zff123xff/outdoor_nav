// Copyright 2026 outdoor_nav contributors. Apache-2.0
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace nav2_costmap_2d
{
namespace square_inflation
{
// Grid offsets and result are in cells. Only the source has area.
inline double distance(int dx, int dy)
{
  return std::hypot(std::max(0., std::abs(dx) - 0.5), std::max(0., std::abs(dy) - 0.5));
}

// The closest square within a source row minimizes |dx| for every target row.
// Combine all such rows before writing the master, so newly written costs
// cannot seed the same update. Work is bounded by the vertical kernel span.
template<class Seed, class Cost, class Write>
void apply(
  int width, int height, int x0, int y0, int x1, int y1, int radius,
  Seed seed, Cost cost, Write write)
{
  if (x0 >= x1 || y0 >= y1 || radius <= 0) {return;}
  const int left = std::max(0, x0 - radius), right = std::min(width, x1 + radius);
  const int span = x1 - x0;
  std::vector<int> dx(right - left);
  std::vector<unsigned char> result(static_cast<size_t>(span) * (y1 - y0), 0);
  for (int sy = std::max(0, y0 - radius); sy < std::min(height, y1 + radius); ++sy) {
    int gap = radius + 1;
    bool any = false;
    for (int x = left; x < right; ++x) {
      if (seed(static_cast<size_t>(sy) * width + x)) {
        gap = 0;
        any = true;
      } else if (gap <= radius) {
        ++gap;
      }
      dx[x - left] = gap;
    }
    if (!any) {continue;}
    for (int x = right - 2; x >= x0; --x) {
      dx[x - left] = std::min(dx[x - left], dx[x + 1 - left] + 1);
    }
    for (int y = std::max(y0, sy - radius); y < std::min(y1, sy + radius + 1); ++y) {
      auto * row = result.data() + static_cast<size_t>(y - y0) * span;
      const int dy = std::abs(y - sy);
      for (int x = x0; x < x1; ++x) {
        const int offset = dx[x - left];
        if (offset <= radius) {
          row[x - x0] = std::max(row[x - x0], cost(offset, dy));
        }
      }
    }
  }
  for (int y = y0; y < y1; ++y) {
    for (int x = x0; x < x1; ++x) {
      const auto value = result[static_cast<size_t>(y - y0) * span + (x - x0)];
      if (value) {write(static_cast<size_t>(y) * width + x, value);}
    }
  }
}
}  // namespace square_inflation
}  // namespace nav2_costmap_2d
