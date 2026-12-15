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

// Signed distance between a convex polygon and a closed axis-aligned square.
// Outside: exact Euclidean clearance. Inside: negative minimum separating
// translation (SAT penetration depth). Contact is zero. The getter avoids
// allocating an extra polygon during each g2o residual evaluation.
template<class GetPoint>
inline double signedCellDistance(size_t count, GetPoint get,
  double cx, double cy, double half)
{
  if (count < 3 || !(half >= 0.)) {return -std::numeric_limits<double>::infinity();}
  double separation = -std::numeric_limits<double>::infinity();
  const auto axis = [&](double nx, double ny) {
    const double norm = std::hypot(nx, ny);
    if (norm < 1e-12) {return;}
    nx /= norm; ny /= norm;
    double lo = std::numeric_limits<double>::infinity(), hi = -lo;
    for (size_t i = 0; i < count; ++i) {
      const auto p = get(i);
      const double d = nx * (p.x - cx) + ny * (p.y - cy);
      lo = std::min(lo, d); hi = std::max(hi, d);
    }
    const double radius = half * (std::abs(nx) + std::abs(ny));
    separation = std::max(separation, std::max(lo - radius, -hi - radius));
  };
  axis(1., 0.); axis(0., 1.);
  for (size_t i = 0; i < count; ++i) {
    const auto a = get(i), b = get((i + 1) % count);
    axis(b.y - a.y, a.x - b.x);
  }
  if (separation <= 0.) {return separation;}

  // For disjoint convex polygons a closest pair includes a vertex of one
  // polygon and an edge of the other (parallel edges are covered too).
  double best2 = std::numeric_limits<double>::infinity();
  const Point corners[] = {{cx-half,cy-half},{cx+half,cy-half},
    {cx+half,cy+half},{cx-half,cy+half}};
  for (size_t i = 0; i < count; ++i) {
    const auto a = get(i), b = get((i+1)%count);
    const double dx = std::max(0., std::abs(a.x-cx)-half);
    const double dy = std::max(0., std::abs(a.y-cy)-half);
    best2 = std::min(best2, dx*dx+dy*dy);
    const double ex = b.x-a.x, ey = b.y-a.y, len2 = ex*ex+ey*ey;
    for (const auto & c : corners) {
      const double t = len2 > 0. ?
        std::max(0., std::min(1., ((c.x-a.x)*ex+(c.y-a.y)*ey)/len2)) : 0.;
      const double ux = c.x-a.x-t*ex, uy = c.y-a.y-t*ey;
      best2 = std::min(best2, ux*ux+uy*uy);
    }
  }
  return std::sqrt(best2);
}

inline bool lethal(unsigned char cost) {return cost == 254u;}
}  // namespace lethal_geometry
}  // namespace teb_local_planner
