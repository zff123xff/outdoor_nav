// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace teb_local_planner
{
namespace lethal_geometry
{
struct Point {double x, y;};

// SAT for convex polygon vs. closed axis-aligned cell. Contact counts as
// overlap; cells are squares, not centre samples. Polygon must be convex.
inline bool intersectsCell(const std::vector<Point> & polygon,
  double cx, double cy, double half)
{
  if (polygon.size() < 3) {return true;}
  const auto separated = [&](double nx, double ny) {
    double lo = std::numeric_limits<double>::infinity(), hi = -lo;
    for (const auto & p : polygon) {
      const double d = nx * (p.x - cx) + ny * (p.y - cy);
      lo = std::min(lo, d);
      hi = std::max(hi, d);
    }
    const double radius = half * (std::abs(nx) + std::abs(ny));
    const double eps = 1e-10 * (std::abs(nx) + std::abs(ny));
    return lo > radius + eps || hi < -radius - eps;
  };
  if (separated(1., 0.) || separated(0., 1.)) {return false;}
  for (size_t i = 0; i < polygon.size(); ++i) {
    const auto & a = polygon[i];
    const auto & b = polygon[(i + 1) % polygon.size()];
    if (separated(b.y - a.y, a.x - b.x)) {return false;}
  }
  return true;
}

inline bool convex(const std::vector<Point> & polygon)
{
  if (polygon.size() < 3) {return false;}
  for (const auto & p : polygon) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {return false;}
  }
  // Every vertex must be on the same side of every directed edge;
  // also reject repeated vertices and zero-area or self-crossing outlines.
  int orientation = 0;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const auto & a = polygon[i];
    const auto & b = polygon[(i + 1) % polygon.size()];
    const double dx = b.x - a.x, dy = b.y - a.y;
    if (std::hypot(dx, dy) < 1e-9) {return false;}
    for (const auto & c : polygon) {
      const double cross = dx * (c.y - a.y) - dy * (c.x - a.x);
      if (std::abs(cross) < 1e-12) {continue;}
      const int sign = cross > 0. ? 1 : -1;
      if (orientation && sign != orientation) {return false;}
      orientation = sign;
    }
  }
  return orientation != 0;
}

inline bool lethal(unsigned char cost) {return cost == 254u;}
}  // namespace lethal_geometry
}  // namespace teb_local_planner
