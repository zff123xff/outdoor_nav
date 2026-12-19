// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <utility>
#include <memory>
#include <unordered_map>
#include <vector>
#include "teb_local_planner/equivalence_relations.h"

namespace teb_local_planner::winding
{
struct Point {double x, y;};
using Points = std::vector<Point>;

// Quantize relative to a cell center, not world zero (rolling origin).
inline Points components(const Points & cells, double step)
{
  if (cells.empty() || !std::isfinite(step) || step <= 0.) return cells;
  auto key = [](int x, int y) {
    return (uint64_t(uint32_t(x)) << 32) | uint32_t(y);
  };
  struct Pixel {int x, y; Point p;};
  std::unordered_map<uint64_t, Pixel> remaining;
  remaining.reserve(cells.size());
  for (const auto & p : cells) {
    const double x = (p.x - cells.front().x) / step, y = (p.y - cells.front().y) / step;
    if (!std::isfinite(x) || !std::isfinite(y) || std::abs(x) > 1e8 || std::abs(y) > 1e8 ||
      std::abs(x - std::round(x)) > 1e-4 || std::abs(y - std::round(y)) > 1e-4) return cells;
    Pixel v{int(std::round(x)), int(std::round(y)), p};
    remaining.emplace(key(v.x, v.y), v);
  }
  Points result;
  std::vector<Pixel> queue;
  while (!remaining.empty()) {
    queue.clear();
    queue.push_back(remaining.begin()->second);
    remaining.erase(remaining.begin());
    double sx = 0., sy = 0.;
    for (size_t i = 0; i < queue.size(); ++i) {
      const auto v = queue[i];
      sx += v.x;
      sy += v.y;
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          auto it = remaining.find(key(v.x + dx, v.y + dy));
          if (it == remaining.end()) continue;
          queue.push_back(it->second);
          remaining.erase(it);
        }
      }
    }
    const auto distance = [&](const Pixel & v) {
      const double x = v.x * double(queue.size()) - sx, y = v.y * double(queue.size()) - sy;
      return x*x + y*y;
    };
    const auto best = std::min_element(queue.begin(), queue.end(), [&](const Pixel & a, const Pixel & b) {
      const double da = distance(a), db = distance(b);
      return da == db ? (a.x < b.x || (a.x == b.x && a.y < b.y)) : da < db;
    });
    result.push_back(best->p);
  }
  return result;
}

// For common endpoints, subtracting two signed crossing vectors gives
// the winding of one path followed by the reverse of the other. A half-open
// Y test counts a vertex on the ray only once.
class Signature final : public EquivalenceClass
{
  std::shared_ptr<const Points> basis_;
  std::vector<int> counts_;
  bool valid_{false};

public:
  Signature(std::shared_ptr<const Points> basis, const Points & path)
  : basis_(std::move(basis)), counts_(basis_->size(), 0)
  {
    if (path.size() < 2) return;
    for (auto p : path) if (!std::isfinite(p.x) || !std::isfinite(p.y)) return;
    for (size_t j = 0; j < basis_->size(); ++j) {
      const auto o = (*basis_)[j];
      if (!std::isfinite(o.x) || !std::isfinite(o.y)) return;
      for (size_t i = 1; i < path.size(); ++i) {
        const auto a = path[i-1], b = path[i];
        if (o.y < std::min(a.y,b.y) || o.y > std::max(a.y,b.y)) continue;
        const double side = (b.x-a.x)*(o.y-a.y) - (b.y-a.y)*(o.x-a.x);
        if (std::abs(side) < 1e-12 && o.x >= std::min(a.x,b.x) && o.x <= std::max(a.x,b.x)) return;
        if (a.y <= o.y && b.y > o.y && side > 0.) ++counts_[j];
        if (b.y <= o.y && a.y > o.y && side < 0.) --counts_[j];
      }
    }
    valid_ = true;
  }

  bool isEqual(const EquivalenceClass & other) const override
  {
    auto p = dynamic_cast<const Signature *>(&other);
    return valid_ && p && p->valid_ && basis_ == p->basis_ && counts_ == p->counts_;
  }
  bool isValid() const override {return valid_;}
  bool isReasonable() const override {return valid_;}
};

struct SearchBudget
{
  using Clock = std::chrono::steady_clock;
  Clock::time_point deadline = Clock::time_point::max();
  int expansions = 0, paths = 0, max_nodes = 0, max_paths = 0;
  void start(int nodes, int candidates, double ms)
  {
    expansions = paths = 0;
    max_nodes = nodes;
    max_paths = candidates;
    deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double, std::milli>(ms));
  }
  bool exhausted() const
  {
    return (max_nodes && expansions >= max_nodes) || (max_paths && paths >= max_paths) ||
      Clock::now() >= deadline;
  }
};
}  // namespace teb_local_planner::winding
