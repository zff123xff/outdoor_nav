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

// Quantize observed Z in odom into 10 cm bands. Only actually sampled
// bands are retained; do not invent occupied heights between returns.
constexpr double height_band_m = 0.10;
inline int64_t heightBand(double z)
{
  return static_cast<int64_t>(std::floor(z / height_band_m));
}

inline void addHeightBand(std::vector<int64_t> & bins, int64_t bin)
{
  if (std::find(bins.begin(), bins.end(), bin) == bins.end()) {bins.push_back(bin);}
}

struct HitSample
{
  int64_t stamp;
  int count;
  std::vector<int64_t> bins;
};

struct HeightEvidence
{
  int64_t bin;
  int misses{0};
  int64_t last_miss{0};
  bool free_this_frame{false};
};

struct Cell
{
  bool occupied{false};
  int64_t last_hit{0};
  std::vector<HitSample> pending;
  std::vector<HeightEvidence> bands;

  void addBand(int64_t bin)
  {
    if (std::none_of(bands.begin(), bands.end(),
      [=](const HeightEvidence & b) {return b.bin == bin;}))
    {bands.push_back({bin});}
  }

  void resetFrame()
  {
    for (auto & b : bands) {b.free_this_frame = false;}
  }

  bool allFreeThisFrame() const
  {
    return !bands.empty() && std::all_of(bands.begin(), bands.end(),
      [](const HeightEvidence & b) {return b.free_this_frame;});
  }

  void expire(int64_t stamp, int64_t window)
  {
    if (occupied) {return;}
    pending.erase(std::remove_if(pending.begin(), pending.end(),
      [=](const HitSample & h) {return stamp - h.stamp > window;}), pending.end());
    bands.clear();
    for (const auto & h : pending) {
      for (const auto bin : h.bins) {addBand(bin);}
    }
  }

  void hit(int64_t stamp, int count, const std::vector<int64_t> & bins,
    int threshold, int64_t window)
  {
    if (stamp <= last_hit || count <= 0 || bins.empty()) {return;}
    last_hit = stamp;
    // Any hit in the XY column vetoes clearing that frame and resets
    // outstanding miss streaks, even when below the marking threshold.
    if (occupied) {
      for (const auto bin : bins) {addBand(bin);}
      for (auto & b : bands) {
        b.misses = 0;
        b.last_miss = 0;
        b.free_this_frame = false;
      }
      return;
    }
    expire(stamp, window);
    pending.push_back({stamp, std::min(count, threshold), bins});
    for (const auto bin : bins) {addBand(bin);}
    int64_t total = 0;
    for (const auto & sample : pending) {total += sample.count;}
    if (total >= threshold) {
      occupied = true;
      pending.clear();
    }
  }

  // Compare each actual occupied band against the ray height in this XY
  // cell. Bands receive independent evidence across fresh scans; a single
  // ground or overhead ray cannot erase the rest of a tall obstacle.
  void freeRay(double z, double tolerance)
  {
    for (auto & b : bands) {
      const double center = (static_cast<double>(b.bin) + 0.5) * height_band_m;
      if (std::abs(z - center) <= tolerance) {b.free_this_frame = true;}
    }
  }

  bool applyFree(int64_t stamp, int frames, int64_t max_gap)
  {
    if (last_hit == stamp || bands.empty()) {return false;}
    if (!occupied) {
      return allFreeThisFrame();  // contradictory evidence invalidates pending hits
    }
    for (auto it = bands.begin(); it != bands.end();) {
      auto & b = *it;
      if (!b.free_this_frame || stamp <= b.last_miss) {++it; continue;}
      if (b.last_miss == 0 || stamp - b.last_miss > max_gap) {b.misses = 0;}
      b.last_miss = stamp;
      if (++b.misses >= frames) {it = bands.erase(it);} else {++it;}
    }
    // Never turn an unobserved occupied column into free space by age alone.
    return bands.empty();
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
