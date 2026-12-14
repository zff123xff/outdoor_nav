// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

namespace nav2_costmap_2d
{
namespace temporal_evidence
{
// Axis-aligned exclusion in the explicitly configured sensor frame.
struct CropBox
{
  std::vector<double> min{-0.15, -0.075, -0.15};
  std::vector<double> max{0.0, 0.075, 0.15};

  bool valid() const
  {
    if (min.size() != 3 || max.size() != 3) {return false;}
    for (size_t i = 0; i < 3; ++i) {
      if (!std::isfinite(min[i]) || !std::isfinite(max[i]) || min[i] >= max[i]) {
        return false;
      }
    }
    return true;
  }

  bool contains(double x, double y, double z) const
  {
    return x >= min[0] && x <= max[0] && y >= min[1] && y <= max[1] &&
           z >= min[2] && z <= max[2];
  }
};

struct HitSample
{
  int64_t stamp;
  int count;
  double low, high;
};

struct Cell
{
  bool occupied{false};
  double low{0.0}, high{0.0};
  int misses{0};
  int64_t last_miss{0}, last_hit{0};
  unsigned int free_flags{0};  // scratch: reset for every new scan
  std::vector<HitSample> pending;

  void expire(int64_t stamp, int64_t window)
  {
    pending.erase(std::remove_if(pending.begin(), pending.end(),
      [=](const HitSample & h) {return stamp - h.stamp > window;}), pending.end());
    if (!occupied && !pending.empty()) {
      low = pending.front().low;
      high = pending.front().high;
      for (const auto & h : pending) {
        low = std::min(low, h.low);
        high = std::max(high, h.high);
      }
    }
  }

  void hit(int64_t stamp, int count, double z_low, double z_high,
    int threshold, int64_t window)
  {
    if (stamp <= last_hit || count <= 0) {return;}
    misses = 0;
    last_miss = 0;
    last_hit = stamp;
    if (occupied) {
      low = std::min(low, z_low);
      high = std::max(high, z_high);
      return;
    }
    expire(stamp, window);
    pending.push_back({stamp, std::min(count, threshold), z_low, z_high});
    int64_t total = 0;
    low = z_low;
    high = z_high;
    for (const auto & sample : pending) {
      total += sample.count;
      low = std::min(low, sample.low);
      high = std::max(high, sample.high);
    }
    if (total >= threshold) {
      occupied = true;
      pending.clear();
    }
  }

  // A 2-D column may only receive clearing evidence if rays sample both
  // ends of its observed vertical envelope (possibly one ray for a thin
  // obstacle). A ray above/below that envelope cannot clear it.
  void freeRay(double z, double tolerance)
  {
    if (std::abs(z - low) <= tolerance) {free_flags |= 1u;}
    if (std::abs(z - high) <= tolerance) {free_flags |= 2u;}
  }

  bool applyFree(int64_t stamp, int frames, int64_t max_gap)
  {
    if (last_hit == stamp || free_flags != 3u || stamp <= last_miss) {return false;}
    if (!occupied) {return true;}  // contradictory evidence invalidates pending hits
    if (last_miss == 0 || stamp - last_miss > max_gap) {misses = 0;}
    last_miss = stamp;
    return ++misses >= frames;
  }
};

using Cells = std::unordered_map<unsigned int, Cell>;

inline void shift(Cells & cells, int width, int height, int dx, int dy)
{
  if (dx == 0 && dy == 0) {return;}
  Cells next;
  next.reserve(cells.size());
  for (auto & entry : cells) {
    const int x = static_cast<int>(entry.first % width) - dx;
    const int y = static_cast<int>(entry.first / width) - dy;
    if (x >= 0 && x < width && y >= 0 && y < height) {
      next.emplace(static_cast<unsigned int>(y * width + x), std::move(entry.second));
    }
  }
  cells.swap(next);
}

inline bool fresh(int64_t stamp, int64_t now, int64_t max_age)
{
  return stamp > 0 && now >= stamp && now - stamp <= max_age;
}
}  // namespace temporal_evidence
}  // namespace nav2_costmap_2d
