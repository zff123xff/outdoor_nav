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
// Limit positional matching to the first unfinished in-place turn. A run of
// same-XY poses with monotone yaw is one turn, split before a half revolution.
struct RotationWindow
{
  std::size_t begin, end;  // inclusive begin, exclusive end
  bool turning;
};

template<class GetPose>
RotationWindow rotationWindow(std::size_t count, GetPose get, double rx, double ry,
  double yaw, double xy_tol, double yaw_tol, bool active = false)
{
  const auto wrap = [](double a) {return std::remainder(a, 2.*std::acos(-1.));};
  std::size_t begin=0;
  for (std::size_t i=0;i+1<count;++i) {
    const auto p=get(i), q=get(i+1);
    double delta=wrap(q.yaw-p.yaw);
    if (std::hypot(q.x-p.x,q.y-p.y)>1e-6 || std::abs(delta)<1e-6) {continue;}
    std::size_t last=i+1;
    while (last+1<count) {
      const auto a=get(last), b=get(last+1);
      const double turn=wrap(b.yaw-a.yaw);
      if (std::hypot(b.x-p.x,b.y-p.y)>1e-6 || delta*turn<=0. ||
          std::abs(delta+turn)>=std::acos(-1.)-1e-6) {break;}
      delta+=turn;
      ++last;
    }
    // After entry the retained prefix starts at the turn. Keep its target
    // on small position drift; an actual large drift may require reacquisition.
    const bool latched = active && i == 0;
    const double distance = std::hypot(rx-p.x,ry-p.y);
    if (distance > (latched ? 2.*xy_tol : xy_tol)) {return {begin,i+1,false};}
    if (std::abs(wrap(yaw-get(last).yaw))>yaw_tol) {
      return {i,last+1,true};
    }
    begin=last;
    i=last-1;
  }
  return {begin,count,false};
}
// A canonical turn spans less than pi. Count the consecutive interior
// samples already reached in its signed angular direction. Preserve the
// final pose even after overshoot so the remaining error can be corrected.
template<class GetYaw>
std::size_t passedRotationSamples(std::size_t count, GetYaw get, double actual, double target)
{
  if (count < 3) {return 0;}
  const auto wrap = [](double a) {return std::remainder(a, 2.*std::acos(-1.));};
  const double start = get(0);
  const double total = wrap(target - start);
  const double progress = wrap(actual - start);
  if (std::abs(total) < 1e-6 || total*progress <= 0.) {return 0;}
  const double sign = std::copysign(1., total);
  std::size_t passed = 0;
  for (std::size_t i=1; i+1<count; ++i) {
    const double sample = sign*wrap(get(i)-start);
    if (sample > sign*progress + 1e-9 || sample < -1e-9 ||
        sample > std::abs(total) + 1e-9) {break;}
    passed = i;
  }
  return passed;
}
}  // namespace teb_local_planner::path_progress

