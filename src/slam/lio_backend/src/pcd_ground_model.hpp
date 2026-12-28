#pragma once
// Local, conservative floor estimation. No PCL/ROS dependency.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <queue>
#include <stdexcept>
#include <utility>
#include <vector>

namespace pcd_ground {
using Key = std::pair<int64_t, int64_t>;
constexpr double kMaxCoordinate = 1e9;

template<class Point>
bool finite(const Point &p) {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

struct Settings {
  double tile_size = 1.0;
  double tolerance = 0.10;
  // Neighbouring one-metre tiles must agree to within this slope.
  double max_slope = 0.25;
};

template<class Cloud>
class LocalGround {
public:
  struct Tile {
    std::vector<size_t> indices;
    std::optional<double> candidate;
    bool trusted = false;
    std::vector<std::pair<Key, double>> neighbours;
  };

  LocalGround(const Cloud &cloud, Settings settings, std::optional<double> manual)
      : settings_(settings) {
    if (!(settings_.tile_size > 0.0 && settings_.tolerance > 0.0 &&
          settings_.max_slope > 0.0)) throw std::runtime_error("invalid local ground settings");
    for (size_t i = 0; i < cloud.size(); ++i) {
      const auto &p = cloud[i];
      if (!finite(p)) continue;
      if (std::abs(double(p.x)) > kMaxCoordinate || std::abs(double(p.y)) > kMaxCoordinate)
        throw std::runtime_error("PCD coordinates exceed local terrain range");
      tiles_[key(p.x, p.y)].indices.push_back(i);
    }
    std::vector<double> candidates;
    for (auto &[k, tile] : tiles_) {
      tile.candidate = lowSupportedBand(cloud, k, tile.indices);
      if (tile.candidate) candidates.push_back(*tile.candidate);
    }
    if (candidates.empty()) throw std::runtime_error("no spatially supported ground candidates");
    const size_t lower = candidates.size() / 10;
    std::nth_element(candidates.begin(), candidates.begin() + lower, candidates.end());
    seed_height_ = manual.value_or(candidates[lower]);
    std::queue<Key> pending;
    // Start from robust low terrain candidates, not a point-density percentile.
    for (auto &[k, tile] : tiles_) {
      if (tile.candidate && std::abs(*tile.candidate - seed_height_) <= settings_.tolerance) {
        tile.trusted = true;
        pending.push(k);
      }
    }
    // Propagate only across measured, spatially supported neighbouring tiles
    // with a plausible slope. An isolated elevated object is not a ground seed.
    while (!pending.empty()) {
      const Key k = pending.front(); pending.pop();
      const auto z = *tiles_.at(k).candidate;
      for (int dx = -1; dx <= 1; ++dx) for (int dy = -1; dy <= 1; ++dy) {
        if (!dx && !dy) continue;
        const Key next{k.first + dx, k.second + dy};
        auto it = tiles_.find(next);
        if (it == tiles_.end() || it->second.trusted || !it->second.candidate) continue;
        const double limit = settings_.max_slope * settings_.tile_size * std::hypot(dx, dy);
        if (std::abs(*it->second.candidate - z) <= limit) {
          it->second.trusted = true;
          pending.push(next);
        }
      }
    }
    for (auto &[k, tile] : tiles_) {
      if (tile.trusted) ++trusted_count_;
      for (int dx = -1; dx <= 1; ++dx) for (int dy = -1; dy <= 1; ++dy) {
        const Key next{k.first + dx, k.second + dy};
        const auto it = tiles_.find(next);
        if (it != tiles_.end() && it->second.trusted)
          tile.neighbours.emplace_back(next, *it->second.candidate);
      }
    }
    if (!trusted_count_) throw std::runtime_error("no ground tiles agree with reference height");
  }

  double seedHeight() const { return seed_height_; }
  size_t trustedCount() const { return trusted_count_; }
  const std::map<Key, Tile>& tiles() const { return tiles_; }

  // Interpolate only from the 3x3 measured neighbourhood. Without trusted
  // terrain support, return no estimate; callers must not infer free space.
  std::optional<double> height(const Key &k, const Tile &tile, double x, double y) const {
    const auto &neighbours = tile.neighbours;
    if (neighbours.empty()) return std::nullopt;
    const double max_step = settings_.max_slope * settings_.tile_size;
    double base = tile.trusted ? *tile.candidate : neighbours.front().second;
    if (!tile.trusted) {
      if (neighbours.size() < 2) return std::nullopt;
      double lo = base, hi = base;
      for (const auto &n : neighbours) {
        lo = std::min(lo, n.second); hi = std::max(hi, n.second);
      }
      if (hi - lo > max_step) return std::nullopt;
      // Do not extrapolate beyond the axis-aligned bounding box of support tile
      // centres (expanded by half a tile); require actual point evidence.
      int64_t minx = neighbours.front().first.first, maxx = minx;
      int64_t miny = neighbours.front().first.second, maxy = miny;
      for (const auto &n : neighbours) {
        minx = std::min(minx, n.first.first); maxx = std::max(maxx, n.first.first);
        miny = std::min(miny, n.first.second); maxy = std::max(maxy, n.first.second);
      }
      if (k.first < minx || k.first > maxx || k.second < miny || k.second > maxy)
        return std::nullopt;
    }
    double sum = 0.0, weights = 0.0;
    for (const auto &n : neighbours) {
      // Do not mix abruptly different levels such as steps or ledges.
      const double span = settings_.tile_size * std::hypot(
          double(n.first.first - k.first), double(n.first.second - k.second));
      if (tile.trusted && std::abs(n.second - base) >
          settings_.max_slope * span + 1e-9) continue;
      const double cx = (double(n.first.first) + .5) * settings_.tile_size;
      const double cy = (double(n.first.second) + .5) * settings_.tile_size;
      const double d2 = (x-cx)*(x-cx) + (y-cy)*(y-cy);
      const double w = 1.0 / (d2 + .0625 * settings_.tile_size * settings_.tile_size);
      weights += w;
      sum += w * n.second;
    }
    if (weights <= 0.0) return std::nullopt;
    return sum / weights;
  }

private:
  Key key(double x, double y) const {
    return {int64_t(std::floor(x / settings_.tile_size)),
            int64_t(std::floor(y / settings_.tile_size))};
  }
  // Lowest supported height band, requiring ground evidence in three
  // distinct subcells so one vertical return column cannot define terrain.
  std::optional<double> lowSupportedBand(
      const Cloud &cloud, const Key &k, std::vector<size_t> &indices) const {
    if (indices.size() < 3) return std::nullopt;
    std::sort(indices.begin(), indices.end(), [&](size_t a, size_t b) {
      return cloud[a].z < cloud[b].z;
    });
    auto subcell = [&](size_t i) {
      const auto &p = cloud[i];
      int x = std::clamp(int(4.0 * (double(p.x)/settings_.tile_size-k.first)), 0, 3);
      int y = std::clamp(int(4.0 * (double(p.y)/settings_.tile_size-k.second)), 0, 3);
      return y*4+x;
    };
    std::array<size_t, 16> counts{};
    size_t distinct = 0, end = 0;
    for (size_t start = 0; start < indices.size(); ++start) {
      while (end < indices.size() &&
             double(cloud[indices[end]].z)-double(cloud[indices[start]].z) <= settings_.tolerance) {
        if (counts[subcell(indices[end++])]++ == 0) ++distinct;
      }
      if (distinct >= 3) return double(cloud[indices[start+(end-start)/2]].z);
      if (--counts[subcell(indices[start])] == 0) --distinct;
    }
    return std::nullopt;
  }
  Settings settings_;
  double seed_height_ = 0.0;
  size_t trusted_count_ = 0;
  std::map<Key, Tile> tiles_;
};
}  // namespace pcd_ground
