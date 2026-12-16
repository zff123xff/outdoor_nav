// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <utility>
#include <vector>

namespace teb_local_planner::obstacle_candidates
{
// Conservative broad phase. Indices returned in original container order
// so force inclusion, left/right nearest ties and edge ordering are unchanged.
struct Center {double x, y; std::size_t index;};
class Index
{
public:
  bool build(std::vector<Center> centers)
  {
    count_ = centers.size();
    valid_ = std::all_of(centers.begin(), centers.end(), [](const Center &p) {
      return std::isfinite(p.x) && std::isfinite(p.y);
    });
    if (!valid_) {centers_.clear(); return false;}
    centers_ = std::move(centers);
    std::sort(centers_.begin(), centers_.end(), [](const Center &a, const Center &b) {
      return a.x < b.x;
    });
    return true;
  }
  void query(double x, double y, double radius, std::vector<std::size_t> &out) const
  {
    out.clear();
    if (!valid_ || !std::isfinite(x) || !std::isfinite(y) ||
        !std::isfinite(radius) || radius < 0.) {
      out.resize(count_);
      std::iota(out.begin(), out.end(), std::size_t{0});
      return;
    }
    // Roundoff margin includes large world coordinates; never exclude ties.
    const double r = radius + 1e-9*(1.+std::abs(x)+std::abs(y)+radius);
    const auto first = std::lower_bound(centers_.begin(), centers_.end(), x-r,
      [](const Center &a, double value) {return a.x < value;});
    for (auto it=first; it!=centers_.end() && it->x <= x+r; ++it) {
      if (std::abs(it->y-y) <= r) out.push_back(it->index);
    }
    std::sort(out.begin(), out.end());
  }
private:
  std::vector<Center> centers_;
  std::size_t count_{0};
  bool valid_{false};
};
}  // namespace teb_local_planner::obstacle_candidates
