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

inline bool validCorridor(double degrees, double weight)
{
  return degrees > 90. && degrees <= 180. && weight >= 0. && weight <= 1.;
}

// Only soft cells are queried. Sort by square-boundary distance, not quantized
// cost. Equal-distance sources are all eligible as the nearest wall.
struct Offset
{
  int x, y;
  double distance, ux, uy;
  unsigned char cost;
};

template<class Cost>
std::vector<Offset> offsets(int radius, Cost cost)
{
  std::vector<Offset> out;
  for (int y = -radius; y <= radius; ++y) {
    for (int x = -radius; x <= radius; ++x) {
      const auto value = cost(std::abs(x), std::abs(y));
      if (!value || value >= 253 || (!x && !y)) {continue;}
      const double length = std::hypot(x, y);
      out.push_back({x, y, distance(x, y), x / length, y / length, value});
    }
  }
  std::sort(out.begin(), out.end(), [](const Offset & a, const Offset & b) {
      return a.distance < b.distance;
    });
  return out;
}

// The second source contributes once, even for thick or densely sampled walls.
inline unsigned char corridor(
  unsigned char base, const std::vector<const Offset *> & list, double cosine, double weight)
{
  for (size_t i = 1; i < list.size(); ++i) {
    const auto & p = *list[i];
    for (size_t j = 0; j < i && list[j]->distance == list.front()->distance; ++j) {
      const auto & q = *list[j];
      if (q.ux * p.ux + q.uy * p.uy <= cosine + 1e-12) {
        return static_cast<unsigned char>(std::min(252., base + weight * p.cost));
      }
    }
  }
  return base;
}

// The closest square within a source row minimizes |dx| for every target row.
// Combine all such rows before writing the master, so newly written costs
// cannot seed the same update. Work is bounded by the vertical kernel span.
template<class Seed, class Cost, class Write>
void apply(
  int width, int height, int x0, int y0, int x1, int y1, int radius,
  Seed seed, Cost cost, Write write, double weight = 0., double angle = 135.)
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
  if (weight > 0.) {
    // Scatter only actual obstacle offsets into one output row at a time.
    // Reuse the buffers and avoid probing the whole disk at each soft cell.
    const auto kernel = offsets(radius, cost);
    const double cosine = std::cos(angle * std::acos(-1.) / 180.);
    std::vector<std::vector<const Offset *>> candidates(span);
    const int top = std::max(0, y0 - radius);
    const int bottom = std::min(height, y1 + radius);
    std::vector<std::vector<int>> sources(bottom - top);
    for (int sy = top; sy < bottom; ++sy) {
      for (int sx = left; sx < right; ++sx) {
        if (seed(static_cast<size_t>(sy) * width + sx)) {sources[sy - top].push_back(sx);}
      }
    }
    for (int y = y0; y < y1; ++y) {
      auto * row = result.data() + static_cast<size_t>(y - y0) * span;
      for (const auto & p : kernel) {
        const int sy = y + p.y;
        if (sy < top || sy >= bottom) {continue;}
        for (int sx : sources[sy - top]) {
          const int x = sx - p.x - x0;
          if (x >= 0 && x < span && row[x] && row[x] < 253) {
            candidates[x].push_back(&p);
          }
        }
      }
      for (int x = 0; x < span; ++x) {
        auto & list = candidates[x];
        if (list.size() > 1) {row[x] = corridor(row[x], list, cosine, weight);}
        list.clear();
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
