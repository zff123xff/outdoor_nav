#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace nav2_navfn_planner
{
namespace temporary_block
{
template<typename Points>
bool repeated(const Points & points, std::size_t i, double distance)
{
  for (std::size_t j = 0; j < points.size(); ++j) {
    if (j != i && std::hypot(points[i].x - points[j].x, points[i].y - points[j].y)
      <= distance + 1e-9) {return true;}
  }
  return false;
}

// Apply only to the private search grid. Keep one cell of clearance around endpoints.
template<typename Cost>
bool apply(
  Cost * grid, int width, int height, int cx, int cy, const int * start, const int * goal,
  double radius_cells, int blocked)
{
  const auto near = [&](const int * p) {
      return std::hypot(cx - p[0], cy - p[1]) <= radius_cells + 1.;
    };
  const bool hard = radius_cells > 0. && !near(start) && !near(goal);
  const double radius = hard ? radius_cells : 2.;
  const int n = static_cast<int>(std::min<double>(std::max(width, height), std::ceil(radius)));
  for (int dy = -std::min(n, cy); dy <= std::min(n, height - 1 - cy); ++dy) {
    for (int dx = -std::min(n, cx); dx <= std::min(n, width - 1 - cx); ++dx) {
      if (std::hypot(dx, dy) > radius + 1e-9) {continue;}
      auto & value = grid[static_cast<std::size_t>(cy + dy) * width + (cx + dx)];
      if (value < blocked) {value = hard ? blocked : blocked - 1;}
    }
  }
  return hard;
}
}  // namespace temporary_block
}  // namespace nav2_navfn_planner
