// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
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
  int64_t last_hit{0};
};

struct WindowSample
{
  int64_t stamp, bin;
  int count;
};

struct WindowHit
{
  int count{0};
  std::vector<int64_t> bins;
  std::vector<std::pair<int64_t, int>> counts;

  void add(int64_t bin, int threshold)
  {
    for (auto & p : counts) {
      if (p.first == bin) {
        if (p.second < threshold) {++p.second;}
        return;
      }
    }
    counts.emplace_back(bin, 1);
  }
};

struct Cell
{
  bool occupied{false};
  int64_t last_hit{0};
  std::vector<HitSample> pending;
  std::vector<WindowSample> window;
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
    // A real hit protects its own height band, even below the marking
    // threshold. Other bands can still collect independent free evidence.
    if (occupied) {
      for (const auto bin : bins) {addBand(bin);}
      for (auto & b : bands) {
        if (std::find(bins.begin(), bins.end(), b.bin) == bins.end()) {continue;}
        b.misses = 0;
        b.last_miss = 0;
        b.free_this_frame = false;
        b.last_hit = stamp;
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
      // Do not clear any newly confirmed band in its promotion frame.
      for (auto & b : bands) {b.last_hit = stamp;}
      pending.clear();
    }
  }

  // Use the actual ray Z interval inside this XY cell. Never widen a ray
  // beyond its occupied 10 cm voxel, even with a larger legacy tolerance.
  void freeSegment(double z0, double z1, double tolerance)
  {
    const double lo = std::min(z0, z1), hi = std::max(z0, z1);
    const double trim = std::max(0.0, height_band_m / 2.0 - tolerance);
    for (auto & b : bands) {
      const double lower = static_cast<double>(b.bin) * height_band_m + trim;
      const double upper = (static_cast<double>(b.bin) + 1.0) * height_band_m - trim;
      if ((hi - lo <= 1e-9 && lo >= lower && lo < upper) ||
        (std::min(hi, upper) - std::max(lo, lower) > 1e-9))
      {b.free_this_frame = true;}
    }
  }

  void freeRay(double z, double tolerance) {freeSegment(z, z, tolerance);}

  bool applyFree(int64_t stamp, int frames, int64_t max_gap)
  {
    if (bands.empty()) {return false;}
    if (!occupied) {
      return last_hit != stamp && allFreeThisFrame();
    }
    for (auto it = bands.begin(); it != bands.end();) {
      auto & b = *it;
      if (b.last_hit == stamp || !b.free_this_frame || stamp <= b.last_miss) {
        ++it;
        continue;
      }
      if (b.last_miss == 0 || stamp - b.last_miss > max_gap) {b.misses = 0;}
      b.last_miss = stamp;
      if (++b.misses >= frames) {it = bands.erase(it);} else {++it;}
    }
    // Never turn an unobserved occupied column into free space by age alone.
    return bands.empty();
  }
};

// The gap is between distinct observed free frames, not an occupancy TTL.
// A distant voxel subtends a smaller solid angle; allow sparse evidence to
// accumulate without treating absence of observation as a miss.
inline double clearGap(double range, double base_gap)
{
  return base_gap * (range <= 5.0 ? 1.0 : range <= 10.0 ? 2.0 :
         range <= 20.0 ? 4.0 : 6.0);
}

// Exact XY DDA with entry/exit distance. The visitor intersects the Z
// interval with retained height bands, equivalent to sparse 3-D traversal.
// Coordinates are metres relative to the map origin; direction is unit XY.
template<typename Visitor>
void traceXY(
  double x, double y, double ux, double uy, double end, double res,
  int width, int height, Visitor visit)
{
  if (!(res > 0.0) || !(end > 0.0)) {return;}
  int ix = static_cast<int>(std::floor(x / res));
  int iy = static_cast<int>(std::floor(y / res));
  const int sx = (ux > 0.0) - (ux < 0.0);
  const int sy = (uy > 0.0) - (uy < 0.0);
  const double inf = std::numeric_limits<double>::infinity();
  const double dx = sx ? res / std::abs(ux) : inf;
  const double dy = sy ? res / std::abs(uy) : inf;
  double tx = sx ? ((ix + (sx > 0)) * res - x) / ux : inf;
  double ty = sy ? ((iy + (sy > 0)) * res - y) / uy : inf;
  double entry = 0.0;
  while (ix >= 0 && iy >= 0 && ix < width && iy < height && entry < end) {
    const double exit = std::min({tx, ty, end});
    if (exit - entry > 1e-9) {
      visit(static_cast<unsigned int>(iy * width + ix), entry, exit);
    }
    if (exit >= end) {break;}
    const bool cross_x = tx <= ty;
    const bool cross_y = ty <= tx;
    if (cross_x) {ix += sx; tx += dx;}
    if (cross_y) {iy += sy; ty += dy;}
    entry = exit;
  }
}

using Cells = std::unordered_map<unsigned int, Cell>;

// One timestamp per accepted acquisition, including scans with no marking hits.
// Store per-cell counts in odom, so rolling-window shifts move the history too.
class ScanWindow
{
public:
  void clear() {stamps_.clear();}

  template<class Hits, class Mark, class Trace>
  void update(Cells & cells, const Hits & hits, int64_t stamp, unsigned int frames,
    int64_t max_age, int threshold, Mark mark, int clear_frames, int64_t max_gap, Trace trace)
  {
    if (!frames || (!stamps_.empty() && stamp <= stamps_.back())) {return;}
    stamps_.push_back(stamp);
    while (stamps_.size() > frames || (stamps_.size() > 1 && stamp - stamps_.front() >= max_age)) {
      stamps_.erase(stamps_.begin());
    }
    for (auto & entry : cells) {
      auto & c = entry.second;
      auto & samples = c.window;
      samples.erase(samples.begin(), std::find_if(samples.begin(), samples.end(),
        [&](const WindowSample & h) {return h.stamp >= stamps_.front();}));
      c.bands.erase(std::remove_if(c.bands.begin(), c.bands.end(),
        [&](const HeightEvidence & b) {return b.last_hit < stamps_.front();}), c.bands.end());
      c.resetFrame();
    }
    for (const auto & hit : hits) {
      auto & c = cells[hit.first];
      if (!clear_frames) {
        c.window.push_back({stamp, 0, hit.second.count});
        continue;
      }
      for (const auto & p : hit.second.counts) {
        c.window.push_back({stamp, p.first, p.second});
        c.addBand(p.first);
        for (auto & b : c.bands) {
          if (b.bin == p.first) {b.last_hit = stamp;}
        }
      }
    }
    if (clear_frames) {trace();}
    for (auto it = cells.begin(); it != cells.end();) {
      auto & cell = it->second;
      auto & samples = cell.window;
      for (auto band = cell.bands.begin(); band != cell.bands.end();) {
        // Count at most once per accepted scan. Occlusion breaks the streak.
        if (band->last_hit == stamp || !band->free_this_frame) {
          band->misses = 0;
          ++band;
          continue;
        }
        if (stamp - band->last_miss > max_gap) {band->misses = 0;}
        band->last_miss = stamp;
        if (++band->misses < clear_frames) {++band; continue;}
        samples.erase(std::remove_if(samples.begin(), samples.end(),
          [&](const WindowSample & h) {return h.bin == band->bin;}), samples.end());
        band = cell.bands.erase(band);
      }
      int64_t count = 0;
      for (const auto & sample : samples) {count += sample.count;}
      const bool occupied = count >= threshold;
      if (occupied != cell.occupied) {mark(it->first, occupied);}
      cell.occupied = occupied;
      if (samples.empty()) {it = cells.erase(it);} else {++it;}
    }
  }

private:
  std::vector<int64_t> stamps_;
};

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
