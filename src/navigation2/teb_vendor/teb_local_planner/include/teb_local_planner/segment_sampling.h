// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>

namespace teb_local_planner::segment_sampling
{
struct Pose {double x, y, theta;};
constexpr double pi=3.14159265358979323846;
constexpr int max_intervals=256;
// Resolve an exactly antipodal angle deterministically on both paths.
inline double wrap(double a)
{
  const double r=std::remainder(a,2.*pi);
  return r>=pi ? r-2.*pi : r;
}
inline double delta(double from, double to) {return wrap(wrap(to)-wrap(from));}
// Same corner-displacement bound and shortest-angle interpolation as hard
// feasibility checking. Always include an interior sample for a nonzero segment.
inline int intervals(Pose a, Pose b, double radius, double step)
{
  if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.theta) ||
      !std::isfinite(b.x) || !std::isfinite(b.y) || !std::isfinite(b.theta) ||
      !std::isfinite(radius) || !(radius>0.) ||
      !std::isfinite(step) || !(step>0.)) return -1;
  const double sweep=std::hypot(b.x-a.x,b.y-a.y)+
    radius*std::abs(delta(a.theta,b.theta));
  if (!std::isfinite(sweep) || sweep/step>max_intervals) return -1;
  if (sweep==0.) return 1;
  return std::max(2,static_cast<int>(std::ceil(sweep/step)));
}
inline Pose interpolate(Pose a, Pose b, double alpha)
{
  return {a.x+alpha*(b.x-a.x),a.y+alpha*(b.y-a.y),
    wrap(a.theta+alpha*delta(a.theta,b.theta))};
}
struct WorstSample {double alpha{0.}; double distance{std::numeric_limits<double>::infinity()};};
// Freeze the most violated interior sample for this obstacle in the graph.
// The edge reevaluates its distance as both vertices move; the next outer
// iteration selects the sample again. No extra state vertices.
template<class Distance>
WorstSample worstInterior(Pose a, Pose b, int n, Distance distance)
{
  WorstSample result;
  for (int k=1;k<n;++k) {
    const double alpha=static_cast<double>(k)/n;
    const double d=distance(interpolate(a,b,alpha));
    if (std::isnan(d) || d==-std::numeric_limits<double>::infinity())
      return {alpha,std::numeric_limits<double>::quiet_NaN()};
    if (d<result.distance) result={alpha,d};
  }
  return result;
}
}  // namespace teb_local_planner::segment_sampling
