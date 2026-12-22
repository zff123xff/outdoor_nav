// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>

namespace teb_local_planner::path_progress
{
struct Match
{
  std::size_t index;
  double fraction;
  double distance;
};

// The retained prefix starts at vertex zero. The first segment may already
// be partially traversed. Search only forward in arc length, with earliest
// progress winning equal-distance ties (e.g. a self-intersection).
template<class GetPoint>
std::optional<Match> nearest(std::size_t count, GetPoint get, double rx, double ry,
  double start_fraction, double forward_limit)
{
  if (count == 0 || !std::isfinite(rx) || !std::isfinite(ry) ||
      !std::isfinite(start_fraction) || start_fraction < 0. || start_fraction > 1. ||
      !(forward_limit >= 0.)) {return std::nullopt;}
  std::optional<Match> best;
  auto consider = [&](std::size_t i, double t, double x, double y) {
    const double d = std::hypot(x-rx, y-ry);
    if (!std::isfinite(d)) {return;}
    if (!best || d < best->distance - 1e-9) {
      if (t == 1. && i + 1 < count) {++i; t = 0.;}
      best = Match{i, t, d};
    }
  };
  if (count == 1) {
    const auto p = get(0);
    consider(0, 0., p.x, p.y);
    return best;
  }
  double remaining = forward_limit;
  for (std::size_t i = 0; i + 1 < count; ++i) {
    const auto a = get(i), b = get(i+1);
    const double dx = b.x-a.x, dy = b.y-a.y;
    const double length = std::hypot(dx, dy);
    if (!std::isfinite(length) || !std::isfinite(a.x) || !std::isfinite(a.y)) {
      return std::nullopt;
    }
    const double lo = i == 0 ? start_fraction : 0.;
    if (length <= 1e-12) {
      consider(i, lo, a.x, a.y);
      continue;
    }
    const double hi = std::min(1., lo + remaining / length);
    const double t = std::clamp(((rx-a.x)*(dx/length)+(ry-a.y)*(dy/length))/length, lo, hi);
    consider(i, t, a.x+t*dx, a.y+t*dy);
    if (hi < 1.) {break;}
    remaining = std::max(0., remaining-(1.-lo)*length);
  }
  return best;
}
// Monotone SE(2) projection. Heading is only a soft matching coordinate;
// it never creates a window or truncates the later translational guide.
inline double wrapYaw(double a) {return std::remainder(a, 2.*std::acos(-1.));}
inline constexpr double yaw_scale = 0.25;  // equivalent metres per radian
struct GuidePose {double x,y,yaw;};

template<class GetPose>
std::optional<Match> nearestSE2(std::size_t count, GetPose get, GuidePose robot,
  double start_fraction, double forward_limit)
{
  if (!count || !std::isfinite(robot.x) || !std::isfinite(robot.y) ||
      !std::isfinite(robot.yaw) || !std::isfinite(start_fraction) ||
      start_fraction < 0. || start_fraction > 1. || !(forward_limit >= 0.)) return std::nullopt;
  std::optional<Match> best;
  double best_metric = std::numeric_limits<double>::infinity();
  const auto valid = [](GuidePose p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw);
  };
  const auto consider = [&](std::size_t i, double t, GuidePose p) {
    const double xy = std::hypot(robot.x-p.x, robot.y-p.y);
    const double metric = std::hypot(xy, yaw_scale*wrapYaw(robot.yaw-p.yaw));
    if (metric < best_metric-1e-9) {
      if (t == 1. && i+1<count) {++i; t=0.;}
      best = Match{i,t,xy};
      best_metric = metric;
    }
  };
  if (count == 1) {
    const auto p=get(0); if (!valid(p)) return std::nullopt;
    consider(0,0.,p); return best;
  }
  double remaining = forward_limit;
  const double tau = 2.*std::acos(-1.);
  for (std::size_t i=0; i+1<count; ++i) {
    const auto a=get(i), b=get(i+1);
    if (!valid(a) || !valid(b)) return std::nullopt;
    const double dx=b.x-a.x, dy=b.y-a.y, da=wrapYaw(b.yaw-a.yaw);
    const double dtheta=yaw_scale*da;
    const double length=std::hypot(std::hypot(dx,dy),dtheta);
    const double lo=i==0 ? start_fraction : 0.;
    if (length <= 1e-12) {consider(i,lo,a); continue;}
    const double hi=std::min(1.,lo+remaining/length);
    // Test all neighbouring angular lifts, including across the +/-pi seam.
    for (int k=-1; k<=1; ++k) {
      const double r=yaw_scale*(wrapYaw(robot.yaw-a.yaw)+k*tau);
      const double t=std::clamp(((robot.x-a.x)*dx+(robot.y-a.y)*dy+r*dtheta)/
        (length*length),lo,hi);
      consider(i,t,{a.x+t*dx,a.y+t*dy,a.yaw+t*da});
    }
    if (hi<1.) break;
    remaining=std::max(0.,remaining-(1.-lo)*length);
  }
  return best;
}
}  // namespace teb_local_planner::path_progress
