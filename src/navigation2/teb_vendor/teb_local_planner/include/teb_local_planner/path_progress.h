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
}  // namespace teb_local_planner::path_progress
